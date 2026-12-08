"""能力层核心：校验字段、幂等、同时只跑一条 goto、后台等 Adapter。

不直接碰厂家 SDK。这一份只接智元适配器。
/goto 立刻返回句柄；真正移动在 _run_goto 线程里。调用方靠轮询 /status 等终态。
"""

from __future__ import annotations

import json
import logging
import math
import threading
import time
import uuid
from typing import Any, Dict, List, Optional

from navigation.adapters.fake import FakeNavigationAdapter
from navigation.occupancy import maybe_occupancy
from navigation.request_store import IdentityConflict, RequestStore, request_digest, target_binding, with_runtime_store
from navigation.unified_map import canonicalize, from_snapshot, maps_dir, read_map, write_map

# 快照里这些字段有内容就原样带到 /state。
OSD_CHASSIS_KEYS = (
    "battery",
    "chassis_status",
    "robot_mode",
    "odometry",
    "locomotion",
    "safety",
    "alarm_status",
    "devices_info",
    "motors",
    "mainboard",
    "imu_status",
    "imu",
    "stm32_status",
    "collector",
    "transport",
)


def valid_binding(binding, request_id, idempotency_key):
    fields = {'request_id', 'idempotency_key', 'provider_instance_id', 'native_task_id', 'generation'}
    return (isinstance(binding, dict) and set(binding) == fields
            and all(type(binding[key]) is str and bool(binding[key]) for key in fields)
            and binding['request_id'] == request_id and binding['idempotency_key'] == idempotency_key)


def verified_cancel_terminal(proof, binding, *, after_ns, max_age_sec=1.):
    if not isinstance(binding, dict) or not isinstance(proof, dict) or proof.get('binding') != binding:
        return None
    receipt, motion = proof.get('receipt'), proof.get('motion')
    if (not isinstance(receipt, dict) or not isinstance(motion, dict)
            or receipt.get('binding') != binding or motion.get('binding') != binding
            or receipt.get('completed') is not True
            or receipt.get('state') not in {'CANCELLED', 'SUCCEEDED', 'FAILED', 'TIMED_OUT'}
            or motion.get('stopped') is not True):
        return None
    observed = motion.get('observed_at_unix_ns')
    now = time.time_ns()
    if (type(observed) is not int or observed < after_ns
            or not 0 <= now - observed <= max_age_sec * 1_000_000_000):
        return None
    return receipt['state']

LOGGER = logging.getLogger(__name__)
# 没保存过的图：同一底盘图名得到同一个快照编号。保存成功后换成新编号。
_MAP_ID_NS = uuid.UUID("6ba7b811-9dad-11d1-80b4-00c04fd430c8")

_REQUIRED_CONTEXT = ("task_id", "request_id", "timeout_sec", "idempotency_key")
_TERMINAL = {"SUCCEEDED", "FAILED", "CANCELLED", "TIMED_OUT", "REJECTED"}
# 平台单击：前后 0.1 m/s，左右原地转 0.1 rad/s。left 为正角速度。
_MANUAL_SPEED = {
    "forward": (0.1, 0.0, 0.0),
    "backward": (-0.1, 0.0, 0.0),
    "left": (0.0, 0.0, 0.1),
    "right": (0.0, 0.0, -0.1),
}


class NavigationService:
    def __init__(self, config: Dict[str, Any], *, adapter: Any = None) -> None:
        self.config = config
        self.adapter = adapter or build_adapter(config)
        # Production assembly always supplies a stable path. Injected test adapters
        # remain isolated unless their test explicitly supplies a durable store.
        if adapter is None and str(config.get("adapter") or "").lower() != "fake":
            config = with_runtime_store(config)
            self.config = config
        store_cfg = config.get("request_store") or {}
        if not isinstance(store_cfg, dict):
            raise ValueError("request_store must be an object")
        self._request_store = RequestStore(str(store_cfg.get("path") or ":memory:"), target_binding(config))
        self._store_error = ""
        self._closed = False
        self._lock = threading.Lock()
        self._cancel_lock = threading.Lock()
        self._actions: Dict[str, Dict[str, Any]] = {}  # non-goto map operation handles
        self._goto_actions: Dict[str, Dict[str, Any]] = {}
        self._current_id: Optional[str] = None
        for action in self._request_store.recover():
            self._goto_actions[action["request_id"]] = action
            self._current_id = action["request_id"]
        # An unfinished request retains authority even if a later history row exists.
        for action in self._goto_actions.values():
            if action.get("state") not in _TERMINAL:
                self._current_id = action["request_id"]
                break
        manual_cfg = config.get("manual") if isinstance(config.get("manual"), dict) else {}
        self._manual_step_sec = _positive(manual_cfg.get("step_sec"), 1.0)
        self._manual_lease_sec = _positive(manual_cfg.get("lease_sec"), 1.0)
        self._manual_gen = 0
        self._manual_timer: Optional[threading.Timer] = None
        self._emergency = False
        self._saved_snapshot: Dict[str, str] = {}  # 底盘图名 → 最近一次保存的快照编号
        self._saved_extra: Dict[str, Dict[str, Any]] = {}  # 快照编号 → 角色、业务路线
        self._save_jobs: Dict[str, Dict[str, Any]] = {}  # request_id → 保存结果，同号同参复用
        self._switch_jobs: Dict[str, Dict[str, Any]] = {}  # request_id → 切图结果，同号同参复用
        self._export_jobs: Dict[str, Dict[str, Any]] = {}  # request_id → 导出结果，同号同参复用
        self._export_files: Dict[str, bytes] = {}  # file_id → 完整 zip
        self._upload_jobs: Dict[str, Dict[str, Any]] = {}  # request_id → 恢复结果，同号同参复用
        self._upload_digest: Dict[str, str] = {}  # 快照编号 → 包内容摘要
        self._delete_jobs: Dict[str, Dict[str, Any]] = {}  # request_id → 删除结果，同号同参复用
        self._draw_jobs: Dict[str, Dict[str, Any]] = {}  # request_id → 建图结果，同号同参复用
        self._draw_session: Optional[Dict[str, Any]] = None  # 当前这一次扫图
        # 历史图站点缓存：底下每次要问 GDK 取点，底图加载时工作台会连着问几遍。
        self._stations_cache: Dict[str, Dict[str, Any]] = {}
        from navigation.shelf_service import ShelfService
        self.shelves = ShelfService(self)

    def _request_cancel_capability(self):
        hooks = all(callable(getattr(self.adapter, name, None)) for name in
                    ('cancel_request', 'cancellation_binding', 'cancel_status'))
        ready = getattr(self.adapter, 'request_bound_cancel_ready', None)
        if not hooks:
            return False
        if callable(ready):
            try:
                return ready() is True
            except Exception:
                return False
        return True  # Preserve existing explicit injected adapter protocol.

    def _vendor(self) -> str:
        # 厂家名只用来写日志和错误原因；能力判断一律看 Adapter 有没有那个方法，
        # 这样加新厂家不用再回来改 service.py。
        return str(self.config.get("adapter") or "").strip().lower()

    def _capable(self, name: str) -> bool:
        return callable(getattr(self.adapter, name, None))

    def _requires_fms(self, what: str) -> Optional[Dict[str, Any]]:
        """这份构建没有 FMS 地图包。智元地图在底盘自己的库里。"""
        return _rejected(
            "NAVIGATION_UNAVAILABLE",
            f"{what} needs MATRIX/FMS map packages; adapter={self._vendor() or 'unknown'}",
        )

    def _reconcile_owned_status(self, request_id=None):
        reader = getattr(self.adapter, 'request_status', None)
        if not callable(reader):
            return
        with self._lock:
            action = self._goto_actions.get(request_id or self._current_id or '')
            if not action or action.get('cancel_pending') or action.get('state') in _TERMINAL:
                return
            identity = action['request_id']
        try:
            result = reader(identity)
        except Exception:
            return
        if not isinstance(result, dict) or result.get('request_id') != identity:
            return
        with self._lock:
            if self._goto_actions.get(identity) is not action or action.get('cancel_pending'):
                return
            if result.get('terminal_state') in _TERMINAL:
                action.update(state=result['terminal_state'], terminal_state=result['terminal_state'],
                              error_code=result.get('error_code', ''), message=result.get('message', ''),
                              evidence=result.get('evidence'), stop_verified=result.get('stop_verified', False))
                self._persist_action_locked(action, 'TERMINAL')

    def health(self) -> Dict[str, Any]:
        return {"ok": bool(self.adapter.ready()) and not self._store_error and not self._closed}

    def state(self) -> Dict[str, Any]:
        self._reconcile_cancel()
        self._reconcile_owned_status()
        snap = self.adapter.snapshot()
        ready = bool(snap.get("ready"))
        fragment: Dict[str, Any] = {
            "self_check": {
                "status": 0 if ready and not self._store_error and not self._closed else 1,
                "message": "请求记录不可用" if self._store_error or self._closed else ("就绪" if ready else "导航未就绪"),
            },
            "capabilities": {"request_bound_cancel": self._request_cancel_capability()},
        }
        report = getattr(self.adapter, 'readiness_report', None)
        if callable(report):
            fragment['provider_readiness'] = report()
        position = snap.get("position")
        if isinstance(position, dict) and position.get("x") is not None and position.get("y") is not None:
            fragment["position"] = {
                "x": float(position["x"]),
                "y": float(position["y"]),
                "yaw": float(position.get("yaw") or 0.0),
            }
        map_id = str(snap.get("map_id") or "")
        if map_id:
            fragment["map"] = self._public_map(snap)
        nav_status: Dict[str, Any] = {
            "state": self._public_state(str(snap.get("nav_state") or "")),
        }
        if snap.get("station_id"):
            nav_status["station_id"] = str(snap["station_id"])
        fragment["live_chassis_state"] = dict(nav_status, vendor_state=str(snap.get("nav_state") or ""))
        with self._lock:
            current = self._goto_actions.get(self._current_id or "")
            current = dict(current) if current else None
        if current:
            fragment["request_state"] = current
            if current["state"] not in _TERMINAL:
                nav_status["request_id"] = current["request_id"]
                if current["state"] in {"ACCEPTED", "RUNNING"}:
                    nav_status["state"] = "RUNNING"
            elif current.get("accepted") is True and nav_status["state"] == "IDLE":
                # Legacy clients still bind stop/arrival telemetry by this ID.
                # Retain it only for a physically idle chassis; never replace
                # live RUNNING/FAILED state with a cached terminal outcome.
                nav_status["request_id"] = current["request_id"]
        fragment["navigation_status"] = nav_status
        for key in OSD_CHASSIS_KEYS:
            value = snap.get(key)
            if isinstance(value, dict) and value:
                fragment[key] = value
        return fragment

    def current_status(self) -> Dict[str, Any]:
        self._reconcile_cancel()
        with self._lock:
            action = self._goto_actions.get(self._current_id or "")
            if action and action.get("state") not in _TERMINAL:
                return dict(action)
        snap = self.adapter.snapshot()
        body: Dict[str, Any] = {
            "state": self._public_state(str(snap.get("nav_state") or "IDLE")),
        }
        if snap.get("station_id"):
            body["station_id"] = str(snap["station_id"])
        if snap.get("position"):
            body["position"] = snap["position"]
        if snap.get("map_id"):
            body["map_id"] = snap["map_id"]
        return body

    def status_of(self, request_id: str) -> Dict[str, Any]:
        self._reconcile_cancel(request_id)
        self._reconcile_owned_status(request_id)
        with self._lock:
            action = self._goto_actions.get(request_id) or self._actions.get(request_id)
            if action is None:
                reader = getattr(self.adapter, 'request_status', None)
                restored = reader(request_id) if callable(reader) else None
                return restored or {"accepted": False, "error_code": "NAVIGATION_UNKNOWN_REQUEST", "request_id": request_id}
            return dict(action)

    def map_info(self) -> Dict[str, Any]:
        return self._public_map(self.adapter.snapshot())

    def map_grid(self, map_id: str = "") -> Optional[Dict[str, Any]]:
        """GET /map/grid。只读底图格子和投影，不改图、不切图。"""
        reader = getattr(self.adapter, "raw_grid", None)
        if not callable(reader):
            return None
        key = str(map_id or "").strip()
        if key:
            # 工作台传的是 /maps、/navigation/maps 里的快照编号（UUID），底盘只认图号。
            # 以前原样丢给 raw_grid 做 int()，抛异常就 404 —— 表现为"保存完读图一直失败"。
            try:
                name = self._name_for_map_id(key)
            except Exception:
                name = ""
            if name:
                key = name
        try:
            started = time.time()
            grid = reader(key)
            spent = time.time() - started
            if spent > 1.0:
                LOGGER.warning("map grid slow: map=%s %.1fs", key, spent)
        except Exception as exc:
            LOGGER.warning("map grid failed: %s", exc)
            return None
        return grid if isinstance(grid, dict) else None

    def maps_catalog(self) -> Dict[str, Any]:
        # GET /maps。map_id 是快照编号，map_name 才是底盘图名。
        snap = self.adapter.snapshot()
        current_name = str(snap.get("map_id") or "").strip()
        names = _catalog_names(self.adapter, current_name)
        items = [
            {"map_id": self._snapshot_for(name), "map_name": name}
            for name in names
        ]
        return {
            "current_map_id": self._snapshot_for(current_name) if current_name else "",
            "items": items,
        }

    def map_detail(self, map_id: str) -> Optional[Dict[str, Any]]:
        # GET /maps/{map_id}。快照编号和底盘图名都认（智元 /state 回的就是底盘编号）。
        snap = self.adapter.snapshot()
        current_name = str(snap.get("map_id") or "").strip()
        name = self._name_for_map_id(map_id, snap)
        if not name:
            return None
        stations: List[Dict[str, Any]] = []
        edges: List[Dict[str, Any]] = []
        if name == current_name:
            bundle = _current_bundle(self.adapter, snap)
            stations = bundle["stations"]
            edges = _straight_edges(bundle["edges"], stations)
        else:
            # 历史图也要能读到站点。以前只填当前图，工作台上打开 201 就是空的。
            stations = self._stations_of(name)
        extra = self._saved_extra.get(self._snapshot_for(name)) or {}
        return {
            "map_id": self._snapshot_for(name),
            "map_name": name,
            "stations": stations,
            "roles": list(extra.get("roles") or []),
            "routes": list(extra.get("routes") or []),
            "topology": {"edges": edges},
        }

    def _stations_of(self, map_name: str) -> List[Dict[str, Any]]:
        """按底盘图名取站点，不要求它是当前图。取不到就当空表。

        缓存 5 秒：打开一张图时工作台会连着把底图、站点、栅格都要一遍，
        每次都问 GDK 就是"取图半天"。写点位/切图会主动清这张缓存。
        """
        key = str(map_name or "").strip()
        if not key:
            return []
        now = time.time()
        hit = self._stations_cache.get(key)
        if hit and now - float(hit.get("at") or 0.0) < 5.0:
            return [dict(row) for row in hit.get("rows") or []]
        reader = getattr(self.adapter, "map_stations", None)
        if not callable(reader):
            return []
        try:
            detail = reader(key)
        except Exception as exc:
            LOGGER.warning("map stations failed: map=%s err=%s", key, exc)
            return []
        rows = []
        for point in (detail or {}).get("points") or []:
            rows.append({
                "station_id": str(point.get("id")),
                "name": str(point.get("name") or ""),
                "type": int(point.get("type") or 0),
                "vendor_id": str(point.get("id")),
                "x": round(float(point.get("x") or 0.0), 4),
                "y": round(float(point.get("y") or 0.0), 4),
                "yaw": round(float(point.get("yaw") or 0.0), 4),
            })
        if rows or detail is not None:
            self._stations_cache[key] = {"at": now, "rows": rows}
        return rows

    def _public_map(self, snap: Dict[str, Any]) -> Dict[str, Any]:
        # /state 和 /map 给平台的 map_id 是快照 UUID。底盘图名留在 map_name。
        return _map_fragment(snap)

    def _snapshot_for(self, name: str) -> str:
        saved = self._saved_snapshot.get(str(name or "").strip())
        return saved if saved else snapshot_id(name)

    def refresh_stations(self) -> Dict[str, Any]:
        refresh = getattr(self.adapter, "refresh_stations", None)
        if not callable(refresh):
            return _rejected("NAVIGATION_UNAVAILABLE", "adapter cannot refresh stations")
        result = refresh(pull_occupancy=False)
        if result.get("accepted") is False:
            return {
                "accepted": False,
                "terminal_state": "REJECTED",
                "error_code": str(result.get("error_code") or "NAVIGATION_UNAVAILABLE"),
                "message": str(result.get("message") or "refresh stations failed"),
            }
        snap = self.adapter.snapshot()
        body = _map_fragment(snap)
        body["accepted"] = True
        body["map_id"] = str(result.get("map_id") or body.get("map_id") or "")
        if result.get("occupancy_revision"):
            body["occupancy_revision"] = str(result["occupancy_revision"])
        # 智元会把站点/栅格缓存到 maps/；带上路径方便现场确认
        if isinstance(result.get("local_cache"), dict):
            body["local_cache"] = result["local_cache"]
        return body

    def goto_auto(self, body: Dict[str, Any]) -> Dict[str, Any]:
        # 自由导航。请求体和 /goto 一样，底下走点到点，不看路径。
        if not callable(getattr(self.adapter, "goto_auto", None)):
            return _rejected("NAVIGATION_UNAVAILABLE", "adapter cannot free-navigate")
        return self.goto(body, free=True)

    def goto(self, body: Dict[str, Any], *, free: bool = False) -> Dict[str, Any]:
        error = _validate_context(body)
        if error is not None:
            return error
        station_id = str(body.get("station_id") or "").strip()
        if not station_id:
            return _rejected("NAVIGATION_INVALID_REQUEST", "station_id is required")
        request_id = str(body["request_id"])
        idempotency_key = str(body["idempotency_key"])
        timeout_sec = float(body["timeout_sec"])

        context_check = getattr(self.adapter, 'check_request_context', None)
        if callable(context_check):
            try:
                original = context_check(body)
            except Exception:
                return _rejected('NAVIGATION_EXECUTION_UNKNOWN', 'original request context unavailable')
            if original is not None:
                return original
        try:
            digest = request_digest(body)
        except (TypeError, ValueError):
            return _rejected("NAVIGATION_INVALID_REQUEST", "request must contain finite JSON values")

        with self._lock:
            if self._store_error or self._closed:
                return _rejected("NAVIGATION_PERSISTENCE_FAILED", self._store_error or "service is closed")
            # Replay lookup precedes current readiness/map checks: an old handle
            # remains queryable after a map change or device outage, with no send.
            try:
                existing = self._request_store.lookup(request_id, idempotency_key, digest)
            except IdentityConflict as exc:
                return _rejected("NAVIGATION_IDEMPOTENCY_CONFLICT", str(exc))
            except Exception as exc:
                self._store_error = str(exc)
                return _rejected("NAVIGATION_PERSISTENCE_FAILED", "request ledger unavailable")
            if existing is not None:
                return dict(existing)
            if self._emergency:
                return _rejected("EMERGENCY_STOP", "emergency stop is engaged")
            if self._chassis_busy_locked():
                return _rejected("RESOURCE_BUSY", "chassis is busy or a previous navigation requires reconciliation")
            if not self.adapter.ready():
                return _rejected("NAVIGATION_NOT_READY", "navigation adapter not ready")
            known = getattr(self.adapter, "known_station", None)
            if callable(known) and not known(station_id):
                snap = self.adapter.snapshot()
                map_id = str(snap.get("map_id") or "")
                return _rejected("NAVIGATION_UNKNOWN_STATION", f"station_id={station_id} not on map {map_id}".strip())
            action = {
                "accepted": True, "request_id": request_id,
                "task_id": str(body["task_id"]), "station_id": station_id,
                "idempotency_key": idempotency_key,
                "state": "ACCEPTED", "terminal_state": None,
                "error_code": "", "message": "", "evidence": None,
                "dispatch_phase": "PREPARED",
            }
            prepare = getattr(self.adapter, 'prepare_request', None)
            if callable(prepare):
                try:
                    reserved = prepare(request_id=request_id, task_id=action['task_id'], station_id=station_id,
                                       idempotency_key=idempotency_key, timeout_sec=timeout_sec)
                except Exception:
                    return _rejected('NAVIGATION_EXECUTION_UNKNOWN', 'native reservation is unresolved')
                if not isinstance(reserved, dict) or reserved.get('accepted') is not True:
                    rejected = reserved if isinstance(reserved, dict) else _rejected('NAVIGATION_EXECUTION_UNKNOWN', 'native reservation unavailable')
                    # 底盘没接（例如规划器算不出路径）：落一条终态记录并放进内存，
                    # 否则 status_of 只查内存，工作台拿 request_id 只能拿到
                    # NAVIGATION_UNKNOWN_REQUEST，页面永远显示"没有这次操作"。
                    recorded = _record_rejection(self._request_store, rejected, body, digest)
                    self._goto_actions[request_id] = recorded
                    return rejected
            try:
                self._request_store.insert(action, digest)
            except Exception as exc:
                self._store_error = str(exc)
                return _rejected("NAVIGATION_PERSISTENCE_FAILED", "request intent could not be persisted; not sent")
            self._goto_actions[request_id] = action
            self._current_id = request_id

        LOGGER.info("goto accepted: request_id=%s station_id=%s task_id=%s free=%s", request_id, station_id, body.get("task_id"), free)
        worker = threading.Thread(
            target=self._run_goto,
            args=(request_id, station_id, idempotency_key, timeout_sec, free),
            name=f"nav-goto-{request_id}", daemon=True,
        )
        worker.start()
        with self._lock:
            return dict(self._goto_actions[request_id])

    def tune(self, body: Dict[str, Any]) -> Dict[str, Any]:
        setter = getattr(self.adapter, "tune", None)
        if not callable(setter):
            return _rejected("NAVIGATION_UNAVAILABLE", "adapter cannot tune")
        return setter(body or {})

    def tune_status(self, operation_id: str) -> Optional[Dict[str, Any]]:
        reader = getattr(self.adapter, "tune_status", None)
        if not callable(reader):
            return None
        found = reader(operation_id)
        return found if isinstance(found, dict) else None

    def set_speed_level(self, body: Dict[str, Any]) -> Dict[str, Any]:
        """全局导航速度级别 1～100，影响之后所有到站。"""
        raw = body.get("speed_level", body.get("level"))
        try:
            level = int(raw)
        except (TypeError, ValueError):
            return _rejected("NAVIGATION_INVALID_REQUEST", "speed_level must be an integer 1–100")
        if level < 1 or level > 100:
            return _rejected("NAVIGATION_INVALID_REQUEST", "speed_level must be 1–100")
        setter = getattr(self.adapter, "set_speed_level", None)
        if not callable(setter):
            return _rejected("NAVIGATION_UNAVAILABLE", "adapter cannot set speed_level")
        result = setter(level)
        if result.get("accepted") is False:
            return {
                "accepted": False,
                "terminal_state": "REJECTED",
                "error_code": str(result.get("error_code") or "NAVIGATION_UNAVAILABLE"),
                "message": str(result.get("message") or "set speed_level failed"),
            }
        LOGGER.info("speed_level set: %s", level)
        return {
            "accepted": True,
            "speed_level": int(result.get("speed_level") or level),
            "message": result.get("message") or "speed_level updated",
        }

    def get_angular_speed(self) -> Dict[str, Any]:
        getter = getattr(self.adapter, "get_angular_speed", None)
        if not callable(getter):
            return _rejected("NAVIGATION_UNAVAILABLE", "adapter cannot read angular speed")
        result = getter()
        if result.get("accepted") is False:
            return {
                "accepted": False,
                "error_code": str(result.get("error_code") or "NAVIGATION_UNAVAILABLE"),
                "message": str(result.get("message") or "read angular speed failed"),
            }
        return result

    def set_angular_speed(self, body: Dict[str, Any]) -> Dict[str, Any]:
        """全局转向角速度（°/s），写入 nav.robot_max_vel_theta 与 mc.max_rotate_speed。"""
        raw = body.get("angular_speed_deg_s", body.get("deg_s", body.get("angular_speed")))
        try:
            deg_s = float(raw)
        except (TypeError, ValueError):
            return _rejected("NAVIGATION_INVALID_REQUEST", "angular_speed_deg_s must be a number")
        setter = getattr(self.adapter, "set_angular_speed", None)
        if not callable(setter):
            return _rejected("NAVIGATION_UNAVAILABLE", "adapter cannot set angular speed")
        result = setter(deg_s)
        if result.get("accepted") is False:
            return {
                "accepted": False,
                "terminal_state": "REJECTED",
                "error_code": str(result.get("error_code") or "NAVIGATION_UNAVAILABLE"),
                "message": str(result.get("message") or "set angular speed failed"),
            }
        LOGGER.info("angular_speed set: %s deg/s", result.get("angular_speed_deg_s") or deg_s)
        body_out = dict(result)
        body_out.setdefault("message", "angular speed updated")
        body_out.setdefault("needs_reboot", True)
        return body_out

    def reboot_chassis(self, body: Optional[Dict[str, Any]] = None) -> Dict[str, Any]:
        del body
        reboot = getattr(self.adapter, "reboot_chassis", None)
        if not callable(reboot):
            return _rejected("NAVIGATION_UNAVAILABLE", "adapter cannot reboot chassis")
        result = reboot()
        if result.get("accepted") is False:
            return {
                "accepted": False,
                "terminal_state": "REJECTED",
                "error_code": str(result.get("error_code") or "NAVIGATION_UNAVAILABLE"),
                "message": str(result.get("message") or "reboot failed"),
            }
        return {
            "accepted": True,
            "message": result.get("message") or "reboot requested",
        }

    def stop(self, body: Optional[Dict[str, Any]] = None) -> Dict[str, Any]:
        del body
        self._finish_manual()
        vendor = self.adapter.stop()
        if vendor.get("accepted") is False:
            LOGGER.warning(
                "stop not executed by adapter: error=%s message=%s",
                vendor.get("error_code"),
                vendor.get("message"),
            )
            return {
                "accepted": False,
                "terminal_state": "REJECTED",
                "error_code": str(vendor.get("error_code") or "NAVIGATION_UNAVAILABLE"),
                "message": str(vendor.get("message") or "stop unavailable"),
            }
        with self._lock:
            if self._current_id and self._goto_actions[self._current_id]["state"] not in _TERMINAL:
                action = self._goto_actions[self._current_id]
                action["state"] = "CANCELLED"
                action["terminal_state"] = "CANCELLED"
                action["error_code"] = str(vendor.get("error_code") or "")
                action["message"] = str(vendor.get("message") or "stop accepted")
                self._persist_action_locked(action, "TERMINAL")
                LOGGER.info("goto cancelled by stop: request_id=%s", self._current_id)
                return dict(action)
        return {
            "accepted": True,
            "terminal_state": vendor.get("terminal_state") or "CANCELLED",
            "error_code": vendor.get("error_code") or "",
            "message": vendor.get("message") or "no active goto",
        }

    def cancel(self, body: Dict[str, Any]) -> Dict[str, Any]:
        request_id = str(body.get("request_id") or "").strip()
        if not request_id:
            return _rejected("NAVIGATION_INVALID_REQUEST", "request_id is required")
        # A request-scoped cancel must never degrade to global stop(). Apart
        # from stopping a successor, stop-before-goto-dispatch can let a queued
        # worker start moving after the alleged cancellation has completed.
        # An adapter offering cancel_request owns that native dispatch fence.
        with self._cancel_lock:
            with self._lock:
                action = self._goto_actions.get(request_id)
                if action is None:
                    return _rejected("NAVIGATION_UNKNOWN_REQUEST", "unknown request_id")
                if action.get("cancel_response") is not None:
                    return dict(action["cancel_response"])
                if action["state"] in _TERMINAL:
                    return dict(action)
                if self._current_id != request_id:
                    return _rejected("NAVIGATION_REQUEST_MISMATCH", "request no longer owns navigation")
                cancel = getattr(self.adapter, "cancel_request", None)
                if not callable(cancel) or not all(callable(getattr(self.adapter, name, None))
                                                  for name in ('cancellation_binding', 'cancel_status')):
                    return _rejected("NAVIGATION_UNAVAILABLE", "adapter has no original-request cancellation binding")
                action["cancel_pending"] = True
                action["cancel_intent_at_ns"] = time.time_ns()
                key = action["idempotency_key"]
            # Freeze the actual native generation before crossing the POST
            # boundary. An absent binding remains an explicit reconciliation
            # gap, never permission to adopt whichever task is current later.
            binding_reader = getattr(self.adapter, 'cancellation_binding', None)
            try:
                binding = binding_reader(request_id=request_id, idempotency_key=key) if callable(binding_reader) else None
            except Exception:
                binding = None
            if valid_binding(binding, request_id, key):
                with self._lock:
                    action['cancel_binding'] = dict(binding)
                    action['cancel_response'] = {
                        'accepted': False, 'request_id': request_id, 'terminal_state': None,
                        'stop_verified': False, 'error_code': 'NAVIGATION_EXECUTION_UNKNOWN',
                        'message': 'original cancellation intent persisted; reconcile without resend'}
                    if not self._persist_action_locked(action, 'UNCERTAIN'):
                        return _rejected('NAVIGATION_PERSISTENCE_FAILED', 'cancel intent could not be persisted; not sent')
            else:
                with self._lock:
                    action.pop('cancel_pending', None)
                    deferred = action.pop('deferred_result', None)
                    if deferred is not None:
                        action.update(deferred)
                        self._persist_action_locked(action, 'TERMINAL' if action.get('state') in _TERMINAL else 'UNCERTAIN')
                return _rejected('NAVIGATION_UNAVAILABLE', 'original native instance/task/generation binding unavailable')
            try:
                result = cancel(request_id=request_id, idempotency_key=key)
            except Exception:
                LOGGER.exception("original navigation cancellation unresolved: request_id=%s", request_id)
                result = None
            # Cancellation acceptance is not a measured stopped result. The
            # original task stays owned until its completion is reconciled.
            valid = isinstance(result, dict) and result.get("request_id") == request_id
            rejected = valid and result.get("accepted") is False and result.get("rejected") is True
            response = {
                "accepted": bool(valid and result.get("accepted") is True),
                "request_id": request_id,
                "terminal_state": "REJECTED" if rejected else None,
                "cancel_requested": bool(valid and result.get("accepted") is True),
                "stop_verified": False,
                "error_code": (str(result.get("error_code") or "NAVIGATION_CANCEL_REJECTED") if rejected
                               else "NAVIGATION_CANCEL_PENDING" if valid and result.get("accepted") is True
                               else "NAVIGATION_EXECUTION_UNKNOWN"),
                "message": "original cancellation rejected" if rejected else "original cancellation requires stop verification",
            }
            with self._lock:
                action["cancel_response"] = response
                if rejected:
                    action.pop("cancel_pending", None)
                    deferred = action.pop("deferred_result", None)
                    if deferred is not None:
                        action.update(deferred)
                self._persist_action_locked(action, 'TERMINAL' if action.get('state') in _TERMINAL else 'UNCERTAIN')
            return dict(response)

    def _reconcile_cancel(self, request_id=None):
        """GET-only reconciliation of the original receipt and measured stop.

        No POST, global stop, retry, recovery, or local deferred-result inference
        is permitted. A missing native proof hook leaves the original pending.
        """
        reader = getattr(self.adapter, 'cancel_status', None)
        if not callable(reader):
            return
        with self._cancel_lock:
            with self._lock:
                request_id = request_id or self._current_id
                action = self._goto_actions.get(request_id)
                if (not action or not action.get('cancel_pending')
                        or self._current_id != request_id or not action.get('cancel_binding')
                        or action.get('cancel_response') is None):
                    return
                binding = dict(action['cancel_binding'])
                key, after_ns = action['idempotency_key'], action['cancel_intent_at_ns']
            try:
                proof = json.loads(json.dumps(reader(request_id=request_id, idempotency_key=key,
                                                     binding=dict(binding)), allow_nan=False))
            except Exception:
                return
            terminal = verified_cancel_terminal(proof, binding, after_ns=after_ns)
            if terminal is None:
                return
            with self._lock:
                if (self._goto_actions.get(request_id) is not action or self._current_id != request_id
                        or action.get('cancel_binding') != binding or not action.get('cancel_pending')):
                    return
                action.update(state=terminal, terminal_state=terminal, stop_verified=True,
                              error_code='', message='original receipt and fresh measured stop verified',
                              evidence=proof)
                action.pop('cancel_pending', None)
                action.pop('deferred_result', None)
                action['cancel_response'].update(terminal_state=terminal, stop_verified=True,
                                                error_code='', message=action['message'])
                self._persist_action_locked(action, 'TERMINAL')

    def load_map(self, body: Dict[str, Any]) -> Dict[str, Any]:
        # POST /load_map。Gateway 传的是快照 UUID。对上当前图就交栅格，不切底盘。
        map_id = str(body.get("map_id") or "").strip()
        if not map_id:
            return _rejected("NAVIGATION_INVALID_REQUEST", "map_id is required")
        snap = self.adapter.snapshot()
        current_name = str(snap.get("map_id") or "").strip()
        public_id = str(self._public_map(snap).get("map_id") or "").strip()
        same_map = bool(current_name) and map_id in {current_name, public_id}
        directory = maps_dir(self.config)
        applied = same_map
        payload: Optional[Dict[str, Any]] = None
        try:
            if body.get("save_current"):
                payload = from_snapshot(snap, map_id=map_id)
                write_map(directory, payload)
            elif isinstance(body.get("stations"), list):
                payload = canonicalize(map_id, body["stations"])
                write_map(directory, payload)
            elif same_map:
                try:
                    payload = from_snapshot(snap, map_id=current_name)
                except ValueError:
                    payload = {"map_id": current_name, "stations": []}
            else:
                payload = read_map(directory, map_id)
        except FileNotFoundError:
            if same_map:
                try:
                    payload = from_snapshot(snap, map_id=current_name)
                except ValueError:
                    payload = {"map_id": current_name, "stations": []}
            else:
                result = self.adapter.load_map(map_id)
                if not result.get("accepted"):
                    return {
                        "accepted": False,
                        "terminal_state": "REJECTED",
                        "error_code": result.get("error_code") or "NAVIGATION_UNKNOWN_MAP",
                        "message": result.get("message") or f"unified map not found: {map_id}",
                    }
                snap = self.adapter.snapshot()
                return _load_map_ok(str(result.get("map_id") or map_id), snap, self.adapter)
        except ValueError as exc:
            return _rejected("NAVIGATION_INVALID_REQUEST", str(exc))
        if payload is None:
            return _rejected("NAVIGATION_UNKNOWN_MAP", f"unified map not found: {map_id}")
        result = {"accepted": True}
        if not same_map or body.get("save_current") or isinstance(body.get("stations"), list):
            apply = getattr(self.adapter, "apply_map", None)
            if not callable(apply):
                return _rejected("NAVIGATION_UNAVAILABLE", "adapter cannot apply unified map")
            result = apply(payload["map_id"], payload["stations"])
            if not result.get("accepted"):
                return {
                    "accepted": False,
                    "terminal_state": "REJECTED",
                    "error_code": result.get("error_code") or "NAVIGATION_UNAVAILABLE",
                    "message": result.get("message") or "apply unified map failed",
                }
            applied = True
            map_id = str(result.get("map_id") or payload["map_id"])
        if not applied:
            return _rejected("NAVIGATION_UNAVAILABLE", "adapter cannot apply unified map")
        snap = self.adapter.snapshot()
        return _load_map_ok(
            map_id,
            snap,
            self.adapter,
            stations=payload.get("stations"),
            occupancy_id=current_name if same_map else "",
        )

    def switch_map(self, body: Dict[str, Any]) -> Dict[str, Any]:
        # POST /maps/switch。用目标图上的位姿切过去，定位恢复才换成当前图。定不上就切回。
        if not self._capable("switch_map"):
            return _rejected("NAVIGATION_UNAVAILABLE", "adapter cannot switch maps")
        request_id = str(body.get("request_id") or "").strip()
        if not request_id or len(request_id) > 128:
            return _rejected("NAVIGATION_INVALID_REQUEST", "request_id is required and must be <= 128 characters")
        map_id = str(body.get("map_id") or "").strip()
        pose = _switch_pose_body(body.get("initial_pose"))
        if isinstance(pose, str):
            return _rejected("NAVIGATION_INVALID_REQUEST", pose)
        fingerprint = json.dumps(
            {"map_id": map_id, "initial_pose": body.get("initial_pose")},
            ensure_ascii=False,
            sort_keys=True,
            default=str,
        )
        with self._lock:
            prior = self._switch_jobs.get(request_id)
            if prior is not None:
                if prior.get("fingerprint") != fingerprint:
                    return _rejected("NAVIGATION_INVALID_REQUEST", "request_id already used with different parameters")
                return dict(prior["result"])
            if self._emergency:
                return _rejected("EMERGENCY_STOP", "emergency stop is engaged")
            if self._chassis_busy_locked():
                return _rejected("RESOURCE_BUSY", "chassis is busy")
        target = self._name_for_map_id(map_id)
        if not target:
            return _rejected("NAVIGATION_UNKNOWN_MAP", "map_id is not in the catalog")
        here = self._chassis_view()
        if here is None:
            return _rejected("NAVIGATION_UNAVAILABLE", "adapter cannot report chassis pose")
        current_name = str(self.adapter.snapshot().get("map_id") or "").strip()
        live_name = str(here.get("map_name") or current_name).strip()
        localized = bool(here.get("ready")) and isinstance(here.get("position"), dict)
        if target == live_name and localized:
            return _rejected("NAVIGATION_INVALID_REQUEST", "map_id is already the current map")
        if localized:
            self._remember_pose(live_name, here["position"])
        if pose is None:
            pose = self._saved_pose(target)
            if pose is None:
                return _rejected("NAVIGATION_INVALID_REQUEST", "no saved pose for this map; initial_pose is required")
        back = here["position"] if localized else None
        switch = getattr(self.adapter, "switch_map", None)
        if not callable(switch):
            return _rejected("NAVIGATION_UNAVAILABLE", "adapter cannot switch maps")
        # 定位已经掉了就用这张图切走之前记下的位姿，直接写上，不再靠激光对。
        moved = switch(target, pose["x"], pose["y"], pose["yaw"], force_pose=not localized)
        if not isinstance(moved, dict) or not moved.get("accepted"):
            return _rejected(
                str((moved or {}).get("error_code") or "NAVIGATION_VENDOR"),
                str((moved or {}).get("message") or "switch failed"),
            )
        timeout = _positive(None, 15.0)
        if not self._wait_on_map(target, timeout):
            restored = None
            if isinstance(back, dict):
                restored = switch(live_name, back["x"], back["y"], back["yaw"], force_pose=True)
            back_ok = (
                isinstance(restored, dict) and restored.get("accepted") and self._wait_on_map(live_name, timeout)
            )
            message = (
                "localization did not recover; previous map was restored"
                if back_ok
                else "localization did not recover and restoring the previous map failed"
            )
            failed = _rejected("NAVIGATION_NOT_READY", message)
            with self._lock:
                self._switch_jobs[request_id] = {"fingerprint": fingerprint, "result": failed}
                self._actions[request_id] = dict(failed)
            return failed
        refresh = getattr(self.adapter, "refresh_stations", None)
        if callable(refresh):
            try:
                # 栅格要带上。Gateway 靠 /load_map 里的占用图把新图上传，平台上报的编号才会换。
                refresh(pull_occupancy=True, adopt_map=True)
            except Exception as exc:
                LOGGER.warning("refresh after map switch failed: %s", exc)
        arrived = self._chassis_view() or {}
        if arrived.get("ready") and isinstance(arrived.get("position"), dict):
            self._remember_pose(str(arrived.get("map_name") or target), arrived["position"])
        result = {
            "accepted": True,
            "request_id": request_id,
            "state": "SUCCEEDED",
            "result": {"map_id": map_id},
        }
        with self._lock:
            self._switch_jobs[request_id] = {"fingerprint": fingerprint, "result": result}
            self._actions[request_id] = dict(result)
        return result

    def relocalize(self, body: Dict[str, Any]) -> Dict[str, Any]:
        # POST /relocalize。掉定位后强制定位，不换图。只给现场用，不进比赛接口面。
        # 站点号优先（遥控开走不知道坐标时最稳）；给位姿必须给移动后的实际位置。
        if not self._capable("relocalize"):
            return _rejected("NAVIGATION_UNAVAILABLE", "adapter cannot relocalize")
        if self._emergency:
            return _rejected("EMERGENCY_STOP", "emergency stop is engaged")
        if self._chassis_busy_locked():
            return _rejected("RESOURCE_BUSY", "chassis is busy")
        station_id = str(body.get("station_id") or "").strip()
        pose = _switch_pose_body(body.get("initial_pose"))
        if isinstance(pose, str):
            return _rejected("NAVIGATION_INVALID_REQUEST", pose)
        if station_id and pose is not None:
            return _rejected("NAVIGATION_INVALID_REQUEST", "station_id and initial_pose are mutually exclusive")
        if not station_id and pose is None:
            return _rejected("NAVIGATION_INVALID_REQUEST", "station_id or initial_pose is required")
        here = self._chassis_view() or {}
        map_name = str(here.get("map_name") or self.adapter.snapshot().get("map_id") or "").strip()
        if not map_name:
            return _rejected("NAVIGATION_UNAVAILABLE", "current map is unknown")
        target_vendor = None
        if station_id:
            resolve = getattr(self.adapter, "station_vendor_id", None)
            target_vendor = resolve(station_id) if callable(resolve) else None
            if target_vendor is None:
                return _rejected("NAVIGATION_UNKNOWN_STATION", f"station_id={station_id} not on map {map_name}")
        call = getattr(self.adapter, "relocalize", None)
        applied = call(station_no=target_vendor, pose=pose)
        if not isinstance(applied, dict) or not applied.get("accepted"):
            return _rejected(
                str((applied or {}).get("error_code") or "NAVIGATION_VENDOR"),
                str((applied or {}).get("message") or "relocalize failed"),
            )
        timeout = _positive(None, 15.0)
        if not self._wait_on_map(map_name, timeout):
            return _rejected("NAVIGATION_NOT_READY", "localization did not recover after relocalize")
        arrived = self._chassis_view() or {}
        position = arrived.get("position") if isinstance(arrived.get("position"), dict) else None
        if position is not None:
            self._remember_pose(map_name, position)
        return {
            "accepted": True,
            "state": "SUCCEEDED",
            "map_id": map_name,
            "mode": applied.get("mode"),
            "station_id": station_id or None,
            "vendor_id": target_vendor,
            "position": position,
        }

    def export_map(self, body: Dict[str, Any]) -> Dict[str, Any]:
        # POST /maps/export。有适配器自己的打包就用它，否则这份构建不提供地图包。
        packer = getattr(self.adapter, "export_package", None)
        if callable(packer):
            return self._export_adapter_package(body, packer)
        return self._requires_fms("map export")

    def _export_adapter_package(self, body: Dict[str, Any], packer: Any) -> Dict[str, Any]:
        request_id = str(body.get("request_id") or "").strip()
        if not request_id or len(request_id) > 128:
            return _rejected("NAVIGATION_INVALID_REQUEST", "request_id is required and must be <= 128 characters")
        map_id = str(body.get("map_id") or "").strip()
        if not map_id:
            return _rejected("NAVIGATION_INVALID_REQUEST", "map_id is required")
        fingerprint = json.dumps({"map_id": map_id}, ensure_ascii=False, sort_keys=True)
        with self._lock:
            prior = self._export_jobs.get(request_id)
            if prior is not None:
                if prior.get("fingerprint") != fingerprint:
                    return _rejected("NAVIGATION_INVALID_REQUEST", "request_id already used with different parameters")
                return dict(prior["result"])
            if self._chassis_busy_locked():
                return _rejected("RESOURCE_BUSY", "chassis is busy")
        target = self._name_for_map_id(map_id)
        if not target:
            return _rejected("NAVIGATION_UNKNOWN_MAP", "map_id is not in the catalog")
        try:
            packed = packer(target)
        except Exception as exc:
            return _rejected("NAVIGATION_VENDOR_UNREACHABLE", str(exc))
        if not isinstance(packed, (bytes, bytearray)) or not packed:
            return _rejected("NAVIGATION_VENDOR", "map package is empty")
        file_id = str(uuid.uuid4())
        result = {
            "accepted": True,
            "request_id": request_id,
            "state": "SUCCEEDED",
            "result": {"file_id": file_id, "download_url": f"/maps/files/{file_id}"},
        }
        with self._lock:
            self._export_files[file_id] = bytes(packed)
            self._export_jobs[request_id] = {"fingerprint": fingerprint, "result": result}
            self._actions[request_id] = dict(result)
        return result

    def _upload_adapter_package(self, body: Dict[str, Any], sender: Any) -> Dict[str, Any]:
        request_id = str(body.get("request_id") or "").strip()
        if not request_id or len(request_id) > 128:
            return _rejected("INVALID_ARGUMENT", "request_id is required and must be <= 128 characters")
        raw = body.get("file")
        if not isinstance(raw, (bytes, bytearray)) or not raw:
            return _rejected("INVALID_ARGUMENT", "file is required")
        name = str(body.get("map_name") or "").strip()
        if not name:
            return _rejected("INVALID_ARGUMENT", "map_name is required")
        if any(ch not in "abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_-" for ch in name):
            return _rejected("INVALID_ARGUMENT", "map_name must be letters, digits, _ or -")
        digest = hashlib.sha256(bytes(raw)).hexdigest()
        fingerprint = json.dumps({"map_name": name, "sha256": digest}, sort_keys=True)
        with self._lock:
            prior = self._upload_jobs.get(request_id)
            if prior is not None:
                if prior.get("fingerprint") != fingerprint:
                    return _rejected("REQUEST_ID_CONFLICT", "request_id already used with different parameters")
                return dict(prior["result"])
            if self._chassis_busy_locked():
                return _rejected("RESOURCE_BUSY", "chassis is busy")
        try:
            sender(name, bytes(raw))
        except Exception as exc:
            return _rejected("NAVIGATION_VENDOR_UNREACHABLE", str(exc))
        result = {
            "accepted": True,
            "request_id": request_id,
            "state": "SUCCEEDED",
            "result": {"map_id": self._snapshot_for(name), "map_name": name},
        }
        with self._lock:
            self._upload_jobs[request_id] = {"fingerprint": fingerprint, "result": result}
            self._actions[request_id] = dict(result)
        return result

    def export_file(self, file_id: str) -> Optional[bytes]:
        # GET /maps/files/{file_id}。导出时留下的 zip，重启就没了。
        key = str(file_id or "").strip()
        if not key or len(key) > 128:
            return None
        with self._lock:
            data = self._export_files.get(key)
        return bytes(data) if data is not None else None

    def upload_map(self, body: Dict[str, Any]) -> Dict[str, Any]:
        # POST /maps/upload。有适配器自己的上传就用它，否则这份构建不收地图包。
        sender = getattr(self.adapter, "upload_package", None)
        if callable(sender):
            return self._upload_adapter_package(body, sender)
        return self._requires_fms("map upload")

    def delete_map(self, map_id: str, body: Dict[str, Any]) -> Dict[str, Any]:
        # DELETE /maps/{map_id}。当前图拒绝删除。其他图按底盘目录里的图名删掉。
        if not self._capable("delete_map"):
            return _rejected("NAVIGATION_UNAVAILABLE", "adapter cannot delete maps")
        request_id = str(body.get("request_id") or "").strip()
        if not request_id or len(request_id) > 128:
            return _rejected("INVALID_ARGUMENT", "request_id is required and must be <= 128 characters")
        wanted = str(map_id or "").strip()
        if not wanted:
            return _rejected("INVALID_ARGUMENT", "map_id is required")
        fingerprint = json.dumps({"map_id": wanted}, sort_keys=True)
        with self._lock:
            prior = self._delete_jobs.get(request_id)
            if prior is not None:
                if prior.get("fingerprint") != fingerprint:
                    return _rejected("REQUEST_ID_CONFLICT", "request_id already used with different parameters")
                return dict(prior["result"])
        name = self._name_for_map_id(wanted)
        if not name:
            failed = _rejected("NAVIGATION_UNKNOWN_MAP", "map_id is not in the catalog")
            self._store_delete(request_id, fingerprint, failed)
            return failed
        current_name = str(self.adapter.snapshot().get("map_id") or "").strip()
        if current_name and name == current_name:
            failed = _rejected("MAP_IN_USE", "current map cannot be deleted")
            self._store_delete(request_id, fingerprint, failed)
            return failed
        drop = getattr(self.adapter, "delete_map", None)
        if callable(drop):
            outcome = drop(name)
            if not isinstance(outcome, dict) or not outcome.get("accepted"):
                message = ""
                code = "NAVIGATION_VENDOR_UNREACHABLE"
                if isinstance(outcome, dict):
                    message = str(outcome.get("message") or "")
                    code = str(outcome.get("error_code") or code)
                return _rejected(code, message or "chassis map delete failed")
        result = {
            "accepted": True,
            "request_id": request_id,
            "state": "SUCCEEDED",
            "result": {"map_id": wanted, "deleted": True},
        }
        self._store_delete(request_id, fingerprint, result)
        return result

    def _store_delete(self, request_id: str, fingerprint: str, result: Dict[str, Any]) -> None:
        with self._lock:
            self._delete_jobs[request_id] = {"fingerprint": fingerprint, "result": result}
            self._actions[request_id] = dict(result)

    def drawing_start(self, body: Dict[str, Any]) -> Dict[str, Any]:
        # POST /maps/drawing/start。智元由适配器自己建图。
        if not self._capable("draw_map"):
            return _rejected("NAVIGATION_UNAVAILABLE", "adapter cannot draw maps")
        if self._drawing_blocking():
            return self._drawing_delegate("start", body)
        return _rejected("NAVIGATION_UNAVAILABLE", "adapter drawing session is synchronous")

    def drawing_preview(self, session_id: str) -> Optional[Dict[str, Any]]:
        # GET /maps/drawing/{session_id}。扫图中的栅格还没有稳定文件，preview 先空着。
        wanted = str(session_id or "").strip()
        with self._lock:
            session = dict(self._draw_session) if isinstance(self._draw_session, dict) else None
        if session is None or session.get("session_id") != wanted:
            return None
        state = str(session.get("state") or "")
        body = {"session_id": wanted, "state": state, "preview": None}
        if session.get("map_id"):
            body["map_id"] = session["map_id"]
        return body

    def drawing_finish(self, body: Dict[str, Any]) -> Dict[str, Any]:
        # POST /maps/drawing/finish。图名已经在开始时交给底盘，这里必须是同一个名字。
        if not self._capable("draw_map"):
            return _rejected("NAVIGATION_UNAVAILABLE", "adapter cannot draw maps")
        if self._drawing_blocking():
            return self._drawing_delegate("finish", body)
        return _rejected("NAVIGATION_UNAVAILABLE", "adapter drawing session is synchronous")

    def drawing_cancel(self, body: Dict[str, Any]) -> Dict[str, Any]:
        # POST /maps/drawing/cancel。不保存，也不接收底盘上半张图。
        if not self._capable("draw_map"):
            return _rejected("NAVIGATION_UNAVAILABLE", "adapter cannot draw maps")
        if self._drawing_blocking():
            return self._drawing_delegate("cancel", body)
        return _rejected("NAVIGATION_UNAVAILABLE", "adapter drawing session is synchronous")

    def _drawing_blocking(self) -> bool:
        """适配器自己走完整个建图会话（智元）。

智元的 start/save/cancel 同步返回，新图编号由底盘分配。由适配器显式声明，service 只做校验和幂等。
        """
        return getattr(self.adapter, "drawing_blocking", False) is True

    def _drawing_delegate(self, action: str, body: Dict[str, Any]) -> Dict[str, Any]:
        """厂家自管建图会话的 start / finish / cancel，接口形状仍按 nav 的来。"""
        request_id = str(body.get("request_id") or "").strip()
        if not request_id or len(request_id) > 128:
            return _rejected("NAVIGATION_INVALID_REQUEST", "request_id is required and must be <= 128 characters")
        session_id = str(body.get("session_id") or "").strip()
        map_name = str(body.get("map_name") or "").strip()
        if action == "start":
            if not map_name or len(map_name) > 256:
                return _rejected("NAVIGATION_INVALID_REQUEST", "map_name is required and must be <= 256 characters")
        elif action in ("finish", "cancel"):
            if not session_id or len(session_id) > 128:
                return _rejected("NAVIGATION_INVALID_REQUEST",
                                 "session_id is required and must be <= 128 characters")
            if action == "finish" and (not map_name or len(map_name) > 256):
                return _rejected("NAVIGATION_INVALID_REQUEST",
                                 "map_name is required and must be <= 256 characters")
        else:
            return _rejected("NAVIGATION_INVALID_REQUEST", f"unknown drawing action: {action}")

        payload = {"op": action, "session_id": session_id, "map_name": map_name}
        fingerprint = json.dumps(payload, ensure_ascii=False, sort_keys=True)
        replay = self._draw_replay(request_id, fingerprint)
        if replay is not None:
            return replay

        if action == "start":
            return self._drawing_delegate_start(request_id, map_name, fingerprint)
        if action == "finish":
            return self._drawing_delegate_finish(request_id, session_id, map_name, fingerprint)
        return self._drawing_delegate_cancel(request_id, session_id, fingerprint)

    def _drawing_delegate_start(self, request_id: str, map_name: str, fingerprint: str) -> Dict[str, Any]:
        with self._lock:
            if self._emergency:
                return _rejected("EMERGENCY_STOP", "emergency stop is engaged")
            if self._chassis_busy_locked():
                return _rejected("RESOURCE_BUSY", "chassis is busy")
            session = self._draw_session
            if isinstance(session, dict) and session.get("state") in ("collecting", "saving"):
                return _rejected("RESOURCE_BUSY", "a map drawing session is already open")
        return_map, return_pose = self._draw_return_pose()
        failed = self._draw_command("start", map_name)
        if failed is not None:
            return failed
        new_session = str(uuid.uuid4())
        result = {
            "accepted": True,
            "request_id": request_id,
            "state": "SUCCEEDED",
            "session_id": new_session,
            # 智元建图时图号还没定，这里先回调用方给的临时名，保存后再报真实 map_id。
            "result": {"session_id": new_session, "state": "collecting", "map_name": map_name},
        }
        with self._lock:
            self._draw_session = {
                "session_id": new_session,
                "state": "collecting",
                "map_name": map_name,
                "return_map": return_map,
                "return_pose": return_pose,
            }
            self._draw_jobs[request_id] = {"fingerprint": fingerprint, "result": result}
            self._actions[request_id] = dict(result)
        return result

    def _drawing_delegate_finish(self, request_id: str, session_id: str, map_name: str,
                                 fingerprint: str) -> Dict[str, Any]:
        with self._lock:
            session = self._draw_session
            if not isinstance(session, dict) or session.get("session_id") != session_id:
                return _rejected("NAVIGATION_INVALID_REQUEST", "unknown drawing session")
            if session.get("state") not in ("collecting", "saving"):
                return _rejected("NAVIGATION_INVALID_REQUEST", "drawing session is not collecting")
            if str(session.get("map_name") or "") != map_name:
                return _rejected("NAVIGATION_INVALID_REQUEST", "map_name does not match the drawing session")
            session["state"] = "saving"
            back_name = str(session.get("return_map") or "")
            back_pose = session.get("return_pose")
        before = str((self._chassis_view() or {}).get("map_name") or "")
        failed = self._draw_command("finish", map_name)
        if failed is not None:
            with self._lock:
                if isinstance(self._draw_session, dict):
                    self._draw_session["state"] = "collecting"
            return failed
        new_id = self._wait_new_map(before)
        refresh = getattr(self.adapter, "refresh_stations", None)
        if callable(refresh):
            try:
                refresh(pull_occupancy=True, adopt_map=True)
            except Exception as exc:
                LOGGER.warning("refresh after map drawing failed: %s", exc)
        if not new_id:
            self._release_draw_session(session_id)
            restored = self._restore_draw_map(back_name, back_pose)
            message = (
                "map drawing did not report a saved map; previous map was restored"
                if restored
                else "map drawing did not report a saved map"
            )
            return _rejected("NAVIGATION_NOT_READY", message)
        self._remember_pose_after_draw(back_name, back_pose)
        result = {
            "accepted": True,
            "request_id": request_id,
            "state": "SUCCEEDED",
            "result": {"map_id": new_id},
        }
        with self._lock:
            if isinstance(self._draw_session, dict):
                self._draw_session["state"] = "saved"
                self._draw_session["map_id"] = new_id
            self._draw_jobs[request_id] = {"fingerprint": fingerprint, "result": result}
            self._actions[request_id] = dict(result)
        return result

    def _drawing_delegate_cancel(self, request_id: str, session_id: str,
                                 fingerprint: str) -> Dict[str, Any]:
        with self._lock:
            session = self._draw_session
            if not isinstance(session, dict) or session.get("session_id") != session_id:
                return _rejected("NAVIGATION_INVALID_REQUEST", "unknown drawing session")
            if session.get("state") not in ("collecting", "saving"):
                return _rejected("NAVIGATION_INVALID_REQUEST", "drawing session is not open")
        failed = self._draw_command("cancel")
        if failed is not None:
            return failed
        forget = getattr(self.adapter, "clear_mapping", None)
        if callable(forget):
            try:
                forget()
            except Exception as exc:
                LOGGER.warning("clear mapping after drawing cancel failed: %s", exc)
        result = {
            "accepted": True,
            "request_id": request_id,
            "state": "SUCCEEDED",
            "result": {"session_id": session_id, "state": "cancelled"},
        }
        with self._lock:
            if isinstance(self._draw_session, dict):
                self._draw_session["state"] = "cancelled"
            self._draw_jobs[request_id] = {"fingerprint": fingerprint, "result": result}
            self._actions[request_id] = dict(result)
        return result

    def _wait_new_map(self, before: str) -> str:
        """智元的图号由底盘分配：保存后当前图就是新图，等它和建图前那张不一样。"""
        timeout = _positive((self.config.get("agibot") or {}).get("drawing_timeout_sec"), 30.0)
        deadline = time.monotonic() + timeout
        while True:
            name = str((self._chassis_view() or {}).get("map_name") or "")
            if name and name != before:
                return name
            if time.monotonic() >= deadline:
                return ""
            time.sleep(0.2)

    def _draw_return_pose(self) -> tuple:
        # 建图前的图和位姿。新图定不上时用这个切回去；定上后还会和它合成更新原图 last_pose。
        here = self._chassis_view() or {}
        if not here.get("ready") or not isinstance(here.get("position"), dict):
            return "", None
        name = str(here.get("map_name") or "").strip()
        try:
            pose = {
                "x": float(here["position"]["x"]),
                "y": float(here["position"]["y"]),
                "yaw": float(here["position"].get("yaw") or 0.0),
            }
        except (KeyError, TypeError, ValueError):
            return "", None
        if not name:
            return "", None
        self._remember_pose(name, pose)
        return name, pose

    def _remember_pose_after_draw(self, return_map: str, return_pose: Any) -> None:
        # 假设新图原点在建图起点。原图估算位姿 = 开始时原图位姿 ⊕ 新图当前位姿。
        name = str(return_map or "").strip()
        if not name or not isinstance(return_pose, dict):
            return
        here = self._chassis_view() or {}
        relative = here.get("position")
        if not isinstance(relative, dict):
            return
        composed = _compose_pose(return_pose, relative)
        if composed is None:
            return
        self._remember_pose(name, composed)
        LOGGER.info(
            "updated previous map pose after drawing: map=%s pose=%s",
            name,
            composed,
        )

    def _restore_draw_map(self, map_name: str, pose: Any) -> bool:
        name = str(map_name or "").strip()
        if not name or not isinstance(pose, dict):
            return False
        switch = getattr(self.adapter, "switch_map", None)
        if not callable(switch):
            return False
        try:
            moved = switch(name, float(pose["x"]), float(pose["y"]), float(pose["yaw"]), force_pose=True)
        except (KeyError, TypeError, ValueError) as exc:
            LOGGER.warning("restore map after drawing failed: %s", exc)
            return False
        if not isinstance(moved, dict) or not moved.get("accepted"):
            return False
        timeout = _positive(None, 15.0)
        if not self._wait_on_map(name, timeout):
            return False
        refresh = getattr(self.adapter, "refresh_stations", None)
        if callable(refresh):
            try:
                refresh(pull_occupancy=True, adopt_map=True)
            except Exception as exc:
                LOGGER.warning("refresh after restoring map failed: %s", exc)
        return True

    def _release_draw_session(self, session_id: str) -> None:
        # 结束没定上时不能一直占着会话。先放弃半张图，再让下一次开始。
        forget = getattr(self.adapter, "clear_mapping", None)
        if callable(forget):
            forget()
        with self._lock:
            session = self._draw_session
            if isinstance(session, dict) and session.get("session_id") == session_id:
                session["state"] = "failed"

    def _draw_replay(self, request_id: str, fingerprint: str) -> Optional[Dict[str, Any]]:
        with self._lock:
            prior = self._draw_jobs.get(request_id)
        if prior is None:
            return None
        if prior.get("fingerprint") != fingerprint:
            return _rejected("NAVIGATION_INVALID_REQUEST", "request_id already used with different parameters")
        return dict(prior["result"])

    def _draw_command(self, action: str, map_name: str = "") -> Optional[Dict[str, Any]]:
        draw = getattr(self.adapter, "draw_map", None)
        if not callable(draw):
            return _rejected("NAVIGATION_UNAVAILABLE", "adapter cannot draw maps")
        outcome = draw(action, map_name)
        if isinstance(outcome, dict) and outcome.get("accepted"):
            return None
        message = ""
        code = "NAVIGATION_VENDOR"
        if isinstance(outcome, dict):
            message = str(outcome.get("message") or "")
            code = str(outcome.get("error_code") or code)
        return _rejected(code, message or "map drawing command failed")

    def _draw_sys(self) -> int:
        status = self._chassis_view() or {}
        try:
            return int(status.get("sys_state"))
        except (TypeError, ValueError):
            return -1

    def _draw_ready(self, map_name: str) -> bool:
        status = self._chassis_view() or {}
        return bool(status.get("ready")) and str(status.get("map_name") or "") == map_name

    def _wait_draw(self, ready) -> bool:
        timeout = _positive(None, 120.0)
        deadline = time.monotonic() + timeout
        while True:
            if ready():
                return True
            if time.monotonic() >= deadline:
                return False
            time.sleep(0.05)

    def _remember_pose(self, map_name: str, position: Dict[str, Any]) -> None:
        name = str(map_name or "").strip()
        if not name or not isinstance(position, dict):
            return
        try:
            row = {
                "x": float(position["x"]),
                "y": float(position["y"]),
                "yaw": float(position.get("yaw") or 0.0),
            }
        except (KeyError, TypeError, ValueError):
            return
        poses = self._load_poses()
        poses[name] = row
        path = self._pose_path()
        try:
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text(json.dumps(poses, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
        except OSError as exc:
            LOGGER.warning("last pose not saved: %s", exc)

    def _saved_pose(self, map_name: str) -> Optional[Dict[str, float]]:
        row = self._load_poses().get(str(map_name or "").strip())
        if not isinstance(row, dict):
            return None
        try:
            return {"x": float(row["x"]), "y": float(row["y"]), "yaw": float(row.get("yaw") or 0.0)}
        except (KeyError, TypeError, ValueError):
            return None

    def _load_poses(self) -> Dict[str, Any]:
        path = self._pose_path()
        try:
            data = json.loads(path.read_text(encoding="utf-8"))
        except (OSError, json.JSONDecodeError):
            return {}
        return data if isinstance(data, dict) else {}

    def _pose_path(self):
        return maps_dir(self.config) / "last_pose.json"

    def _name_for_map_id(self, map_id: str, snap: Optional[Dict[str, Any]] = None) -> str:
        # snap 可传：/maps/{id} 已经取过一次快照，别再取一次（每次都要抢 GDK 主锁）。
        snap = snap if isinstance(snap, dict) else self.adapter.snapshot()
        current_name = str(snap.get("map_id") or "").strip()
        wanted = str(map_id or "").strip()
        for name in _catalog_names(self.adapter, current_name):
            # 快照编号和底盘图号两种都认。
            if name == wanted or self._snapshot_for(name) == wanted:
                return name
        return ""

    def _chassis_view(self) -> Optional[Dict[str, Any]]:
        view = getattr(self.adapter, "chassis_status", None)
        if not callable(view):
            return None
        status = view()
        return status if isinstance(status, dict) else None

    def _wait_on_map(self, map_name: str, timeout: float) -> bool:
        deadline = time.monotonic() + max(float(timeout), 0.0)
        while True:
            status = self._chassis_view() or {}
            if status.get("ready") and str(status.get("map_name") or "") == map_name:
                return True
            if time.monotonic() >= deadline:
                return False
            time.sleep(0.05)

    def save_map(self, body: Dict[str, Any]) -> Dict[str, Any]:
        # POST /maps/save。改当前图已有站点的坐标，不切图、栅格不动。
        # 智元：点位在底盘库里，适配器 save_map 直接整表写回。
        blocked = self._requires_fms("map save")
        native = getattr(self.adapter, "save_map", None)
        if blocked is not None and not callable(native):
            return blocked
        request_id = str(body.get("request_id") or "").strip()
        if not request_id or len(request_id) > 128:
            return _rejected("NAVIGATION_INVALID_REQUEST", "request_id is required and must be <= 128 characters")
        map_id = str(body.get("map_id") or "").strip()
        stations = body.get("stations")
        roles = body.get("roles")
        routes = body.get("routes")
        if not isinstance(stations, list) or not isinstance(roles, list) or not isinstance(routes, list):
            return _rejected("NAVIGATION_INVALID_REQUEST", "stations, roles, and routes must be arrays")
        if "topology" in body and body.get("topology") is not None and not isinstance(body.get("topology"), dict):
            return _rejected("NAVIGATION_INVALID_REQUEST", "topology must be an object")
        try:
            _check_station_poses(stations)
        except ValueError as exc:
            return _rejected("NAVIGATION_INVALID_REQUEST", str(exc))
        fingerprint = json.dumps(
            {
                "map_id": map_id,
                "stations": stations,
                "roles": roles,
                "routes": routes,
                "topology": body.get("topology"),
            },
            ensure_ascii=False,
            sort_keys=True,
            default=str,
        )
        with self._lock:
            prior = self._save_jobs.get(request_id)
            if prior is not None:
                if prior.get("fingerprint") != fingerprint:
                    return _rejected("NAVIGATION_INVALID_REQUEST", "request_id already used with different parameters")
                return dict(prior["result"])
            if self._chassis_busy_locked():
                return _rejected("RESOURCE_BUSY", "chassis is busy")
        snap = self.adapter.snapshot()
        current_name = str(snap.get("map_id") or "").strip()
        if not current_name or map_id != self._snapshot_for(current_name):
            return _rejected("NAVIGATION_UNKNOWN_MAP", "map_id is not the current snapshot")
        if callable(native):
            outcome = native(current_name, stations)
            if not isinstance(outcome, dict) or not outcome.get("accepted"):
                code = "NAVIGATION_UNAVAILABLE"
                message = ""
                if isinstance(outcome, dict):
                    code = str(outcome.get("error_code") or code)
                    message = str(outcome.get("message") or "")
                return _rejected(code, message or "chassis map save failed")
            return self._commit_map_save(request_id, fingerprint, current_name, roles, routes)
        return _rejected("NAVIGATION_UNAVAILABLE", "adapter cannot save maps")

    def _commit_map_save(self, request_id: str, fingerprint: str, current_name: str,
                         roles: List[Any], routes: List[Any]) -> Dict[str, Any]:
        """保存成功后的收尾：换新快照编号、记角色和路线、留幂等结果。

        快照编号每次保存都换新的（底盘图名不变），这样调用方能从 /maps 看出「这是保存后的一份」。
        """
        new_id = str(uuid.uuid4())
        result = {
            "accepted": True,
            "request_id": request_id,
            "state": "SUCCEEDED",
            "result": {"map_id": new_id},
        }
        with self._lock:
            self._saved_snapshot[current_name] = new_id
            self._saved_extra[new_id] = {"roles": roles, "routes": routes}
            self._save_jobs[request_id] = {"fingerprint": fingerprint, "result": result}
            self._actions[request_id] = dict(result)
        return result

    def import_map(self, body: Dict[str, Any]) -> Dict[str, Any]:
        return self._requires_fms("map import")

    def _switch_after_import(self, map_name: str, pose: tuple) -> Optional[Dict[str, Any]]:
        switch = getattr(self.adapter, "switch_map", None)
        if not callable(switch):
            return {
                "accepted": False,
                "terminal_state": "REJECTED",
                "error_code": "NAVIGATION_UNAVAILABLE",
                "imported": True,
                "switched": False,
                "map_name": map_name,
                "message": "map is in the chassis catalog; this backend cannot switch",
            }
        x_m, y_m, yaw = pose
        result = switch(map_name, x_m, y_m, yaw)
        if not isinstance(result, dict) or not result.get("accepted"):
            return {
                "accepted": False,
                "terminal_state": "REJECTED",
                "error_code": (result or {}).get("error_code") or "NAVIGATION_VENDOR",
                "imported": True,
                "switched": False,
                "map_name": map_name,
                "message": (result or {}).get("message") or "switch failed after import",
            }
        refresh = getattr(self.adapter, "refresh_stations", None)
        if callable(refresh):
            try:
                refresh(pull_occupancy=True)
            except Exception as exc:
                LOGGER.warning("refresh after map switch failed: %s", exc)
        return None

    # ------------------------------------------------------------ 工作台（8876）的 /navigation/*
    # 这些口只做参数校验和错误包装，动作全部落到 Adapter 上转发 8877 那一套实现。
    # 只收普通图：高精度那套（hd_* / reloc_hd）不对外，工作台也不消费。
    _WORK_OPS = {
        "point", "point_edit", "point_remove", "switch", "remove_map",
        "cloud", "relocalize", "mapping", "micro",
        "nav_speed", "avoid", "avoid_body", "avoid_tune", "avoid_3d", "nav_mode",
        "point_check",
    }
    # 高精度专用动作：命中时给明确理由，别让人以为是打错了 op。
    _HD_OPS = {
        "hd_scan", "hd_relocalize", "hd_map_switch", "hd_map_remove",
        "hd_mapping", "hd_cloud", "hd_loc_start", "hd_loc_stop", "reloc_hd",
    }

    def work(self, body: Dict[str, Any]) -> Dict[str, Any]:
        call = getattr(self.adapter, "work", None)
        if not callable(call):
            return {"ok": False, "accepted": False, "message": "adapter cannot run work ops"}
        op = str(body.get("op") or "").strip().lower()
        if not op:
            return {"ok": False, "accepted": False, "message": "op is required"}
        if op in self._HD_OPS:
            return {"ok": False, "accepted": False,
                    "message": f"{op} 是高精度模式专用，8001 不提供"}
        if op not in self._WORK_OPS:
            # goto 走 /goto（有幂等和单任务账本），别在工作台里开第二条发车路径。
            return {"ok": False, "accepted": False,
                    "message": f"unsupported op: {op}"}
        if body.get("hd"):
            # 点位写两套库（普通 / 高精度），id 会重号。工作台只做普通图，
            # 这里必须挡掉，否则点会写进高精度库、普通图上找不到。
            return {"ok": False, "accepted": False,
                    "message": "8001 只处理普通图点位，hd 标记不支持"}
        try:
            out = call(op, body)
        except Exception as exc:
            LOGGER.warning("work op=%s failed: %s", op, exc)
            return {"ok": False, "accepted": False, "message": str(exc) or f"{op} failed"}
        result = out if isinstance(out, dict) else {"value": out}
        if op in ("point", "point_edit", "point_remove", "switch", "remove_map", "mapping"):
            # 点位/图变了，历史图站点缓存立刻作废，别让工作台继续读旧表。
            self._stations_cache.clear()
        body_out = {k: v for k, v in result.items() if k != "ok"}
        return {"ok": True, **body_out, "result": result}

    def teleop(self, body: Dict[str, Any]) -> Dict[str, Any]:
        call = getattr(self.adapter, "teleop", None)
        if not callable(call):
            return {"ok": False, "accepted": False, "message": "adapter cannot teleop"}
        op = str(body.get("op") or "").strip().lower()
        if op not in ("enable", "twist", "stop", "disable"):
            return {"ok": False, "accepted": False,
                    "message": "op must be enable, twist, stop or disable"}
        if op == "twist":
            for key in ("vx", "vy", "wz"):
                if key in body and body[key] is not None:
                    try:
                        body[key] = float(body[key])
                    except (TypeError, ValueError):
                        return {"ok": False, "accepted": False,
                                "message": f"{key} must be a number"}
        try:
            out = call(body)
        except Exception as exc:
            LOGGER.warning("teleop op=%s failed: %s", op, exc)
            return {"ok": False, "accepted": False, "message": str(exc) or "teleop failed"}
        result = dict(out) if isinstance(out, dict) else {}
        payload: Dict[str, Any] = {"ok": True, **result}
        if result.get("chassis_released") is False:
            # 退出了网页手动，但底盘遥控任务没释放干净：页面必须知道，否则会以为能切图。
            payload["message"] = str(result.get("warn") or "底盘没释放干净")
        return payload

    def mode(self, body: Dict[str, Any]) -> Dict[str, Any]:
        call = getattr(self.adapter, "set_nav_mode", None)
        if not callable(call):
            return {"ok": False, "accepted": False, "message": "adapter cannot switch mode"}
        wanted = str(body.get("mode") or "").strip().lower()
        if wanted not in ("precision", "normal"):
            return {"ok": False, "accepted": False,
                    "message": "mode must be precision or normal"}
        try:
            call(wanted == "precision")
        except Exception as exc:
            LOGGER.warning("mode=%s failed: %s", wanted, exc)
            return {"ok": False, "accepted": False, "message": str(exc) or "switch mode failed"}
        # 实际模式由 /navigation/view 的 nav_mode.precision 读回，这里只表示受理了。
        return {"ok": True, "accepted": True, "mode": wanted}

    def live_image(self) -> Optional[bytes]:
        call = getattr(self.adapter, "live_png", None)
        if not callable(call):
            return None
        try:
            blob = call()
        except Exception as exc:
            LOGGER.debug("live png unavailable: %s", exc)
            return None
        return blob if isinstance(blob, (bytes, bytearray)) and blob else None

    def logs(self, limit: int = 300) -> Dict[str, Any]:
        call = getattr(self.adapter, "navigation_logs", None)
        if not callable(call):
            return {"ok": False, "lines": []}
        try:
            out = call(limit)
        except Exception as exc:
            LOGGER.warning("navigation logs failed: %s", exc)
            return {"ok": False, "lines": []}
        lines = list((out or {}).get("lines") or [])
        return {"ok": True, "lines": lines}

    def view_extras(self) -> Dict[str, Any]:
        call = getattr(self.adapter, "view_extras", None)
        if not callable(call):
            return {}
        try:
            out = call()
        except Exception as exc:
            LOGGER.debug("view extras unavailable: %s", exc)
            return {}
        return dict(out) if isinstance(out, dict) else {}

    def manual_move(self, body: Dict[str, Any]) -> Dict[str, Any]:
        # 平台 POST .../robot/iot/control/move 的 body。sn 是云端设备号，这台底盘不用。
        command = str(body.get("command") or "").strip().lower()
        if command not in _MANUAL_SPEED and command != "stop":
            return _rejected(
                "NAVIGATION_INVALID_REQUEST",
                "command must be forward, backward, left, right, or stop",
            )
        mode = str(body.get("mode") or "step").strip().lower()
        if command != "stop" and mode not in ("step", "continuous"):
            return _rejected("NAVIGATION_INVALID_REQUEST", "mode must be step or continuous")
        with self._lock:
            if self._emergency and command != "stop":
                return _rejected("EMERGENCY_STOP", "emergency stop is engaged")
            if self._goto_running_locked():
                return _rejected("RESOURCE_BUSY", "chassis is busy")
        if command == "stop":
            self._finish_manual()
            return {"accepted": True, "command": "stop", "mode": "step"}
        move = getattr(self.adapter, "manual_speed", None)
        if not callable(move):
            return _rejected("NAVIGATION_UNAVAILABLE", "manual speed unavailable")
        vx, vy, w = _MANUAL_SPEED[command]
        result = move(enabled=True, vx_m=vx, vy_m=vy, w_rad=w)
        if result.get("accepted") is False:
            return {
                "accepted": False,
                "terminal_state": "REJECTED",
                "error_code": str(result.get("error_code") or "NAVIGATION_VENDOR"),
                "message": str(result.get("message") or "manual speed rejected"),
            }
        hold = self._manual_step_sec if mode == "step" else self._manual_lease_sec
        self._arm_manual(hold)
        return {"accepted": True, "command": command, "mode": mode}

    def emergency(self, body: Dict[str, Any]) -> Dict[str, Any]:
        # 软件急停。车上按钮不走这个口，但拍下后 /state 的 safety.emergency_stop 一样会变。
        if "engaged" not in body or not isinstance(body.get("engaged"), bool):
            return _rejected("NAVIGATION_INVALID_REQUEST", "engaged must be true or false")
        engaged = bool(body["engaged"])
        self._finish_manual()
        trigger = getattr(self.adapter, "emergency_stop", None)
        if not callable(trigger):
            return _rejected("NAVIGATION_UNAVAILABLE", "emergency stop unavailable")
        result = trigger(engaged=engaged)
        if not isinstance(result, dict) or result.get("accepted") is False:
            return {
                "accepted": False,
                "terminal_state": "REJECTED",
                "error_code": str((result or {}).get("error_code") or "NAVIGATION_VENDOR"),
                "message": str((result or {}).get("message") or "emergency stop rejected"),
            }
        if engaged:
            with self._lock:
                self._emergency = True
                shelf_owner = self.shelves.owns(self._current_id)
            # Shelf stop persists its intent and retains worker ownership until
            # fresh original-map stop proof and worker completion are available.
            vendor = self.stop() if shelf_owner else self.adapter.stop()
            if vendor.get("accepted") is False:
                LOGGER.warning(
                    "movement cancel after emergency failed: error=%s message=%s",
                    vendor.get("error_code"),
                    vendor.get("message"),
                )
            with self._lock:
                self._emergency = True
                if (self._current_id and not self.shelves.owns(self._current_id)
                        and self._goto_actions[self._current_id]["state"] not in _TERMINAL):
                    action = self._goto_actions[self._current_id]
                    action["state"] = "CANCELLED"
                    action["terminal_state"] = "CANCELLED"
                    action["message"] = "cancelled by emergency stop"
                    self._persist_action_locked(action, "TERMINAL")
        else:
            with self._lock:
                self._emergency = False
        return {"accepted": True, "engaged": engaged}

    def _goto_running_locked(self) -> bool:
        # A terminal-looking receipt alone cannot release a live shelf worker.
        shelves = getattr(self, 'shelves', None)
        if shelves is not None and shelves.busy():
            return True
        return any(action.get("cancel_pending") or action.get("state") not in _TERMINAL
                   for action in self._goto_actions.values())

    def _chassis_busy_locked(self) -> bool:
        return self._manual_timer is not None or self._goto_running_locked()

    def _arm_manual(self, hold_sec: float) -> None:
        with self._lock:
            self._manual_gen += 1
            gen = self._manual_gen
            if self._manual_timer is not None:
                self._manual_timer.cancel()
            timer = threading.Timer(hold_sec, self._finish_manual, args=(gen,))
            timer.daemon = True
            self._manual_timer = timer
            timer.start()

    def _finish_manual(self, gen: Optional[int] = None) -> None:
        with self._lock:
            if gen is not None and gen != self._manual_gen:
                return
            self._manual_gen += 1
            timer = self._manual_timer
            self._manual_timer = None
        if gen is None and timer is not None:
            timer.cancel()
        move = getattr(self.adapter, "manual_speed", None)
        if not callable(move):
            return
        try:
            move(enabled=False, vx_m=0.0, vy_m=0.0, w_rad=0.0)
        except Exception:
            LOGGER.exception("manual stop failed")

    def _persist_action_locked(self, action: Dict[str, Any], phase: str) -> bool:
        action["dispatch_phase"] = phase
        try:
            self._request_store.save(action, phase)
            return True
        except Exception as exc:
            self._store_error = str(exc)
            action.update(state="UNKNOWN", terminal_state=None, error_code="EXECUTION_UNKNOWN",
                          message="navigation ledger update failed; reconcile original action before retry",
                          dispatch_phase="UNCERTAIN")
            LOGGER.exception("goto ledger update failed: request_id=%s", action.get("request_id"))
            return False

    def close(self) -> None:
        # Closing never sends a movement/cancellation command. It is called after
        # the HTTP server stops; worker updates are fenced by _closed.
        with self._lock:
            self._closed = True
            self._request_store.close()

    def _run_goto(
        self,
        request_id: str,
        station_id: str,
        idempotency_key: str,
        timeout_sec: float,
        free: bool = False,
    ) -> None:
        with self._lock:
            action = self._goto_actions.get(request_id)
            if self._closed or action is None or action["state"] in _TERMINAL:
                return
            action["state"] = "RUNNING"
            # Commit the send boundary before calling any physical provider.
            if not self._persist_action_locked(action, "SENDING"):
                return
        started = time.monotonic()
        try:
            owned = None if free else getattr(self.adapter, 'goto_request', None)
            if callable(owned):
                result = owned(request_id=request_id, task_id=action['task_id'],
                    station_id=station_id, idempotency_key=idempotency_key, timeout_sec=timeout_sec)
            elif free:
                result = self.adapter.goto_auto(station_id=station_id,
                    idempotency_key=idempotency_key, timeout_sec=timeout_sec)
            else:
                result = self.adapter.goto(station_id=station_id,
                    idempotency_key=idempotency_key, timeout_sec=timeout_sec)
        except Exception as exc:
            LOGGER.exception("goto worker failed: request_id=%s", request_id)
            result = {"terminal_state": "UNKNOWN", "error_code": "EXECUTION_UNKNOWN", "message": str(exc)}
            if callable(getattr(self.adapter, 'goto_request', None)):
                result['pending'] = True
        elapsed = time.monotonic() - started
        terminal = str(result.get("terminal_state") or "UNKNOWN")
        if terminal not in _TERMINAL:
            terminal = "UNKNOWN"
        with self._lock:
            action = self._goto_actions.get(request_id)
            if self._closed or action is None or action["state"] in _TERMINAL:
                return
            if result.get('pending') is True and callable(getattr(self.adapter, 'goto_request', None)):
                action.update(error_code='NAVIGATION_EXECUTION_UNKNOWN',
                              message='original native action remains unresolved; ownership retained')
                self._persist_action_locked(action, 'UNCERTAIN')
                return
            completion = {"state": terminal, "terminal_state": terminal if terminal in _TERMINAL else None,
                          "error_code": str(result.get("error_code") or ("EXECUTION_UNKNOWN" if terminal == "UNKNOWN" else "")),
                          "message": str(result.get("message") or ""), "evidence": result.get("evidence"),
                          "elapsed_sec": elapsed}
            if action.get("cancel_pending"):
                action["deferred_result"] = completion
                self._persist_action_locked(action, "UNCERTAIN")
                return
            action.update(completion)
            self._persist_action_locked(action, "TERMINAL" if terminal in _TERMINAL else "UNCERTAIN")
            LOGGER.info("goto finished: request_id=%s station_id=%s state=%s error=%s", request_id, station_id, action["state"], action["error_code"] or "-")

    @staticmethod
    def _public_state(vendor_state: str) -> str:
        mapping = {
            "UNREADY": "IDLE",
            "IDLE": "IDLE",
            "READY": "IDLE",
            "NAVIGATING": "RUNNING",
            "LOCALIZING": "RUNNING",
            "MAPPING": "RUNNING",
            "HOLDING": "RUNNING",
            "PAUSED": "RUNNING",
            "ARRIVED": "SUCCEEDED",
            "ERROR": "FAILED",
            "CANCELLED": "CANCELLED",
        }
        return mapping.get(vendor_state.upper(), vendor_state.upper() or "IDLE")


def _map_fragment(snap: Dict[str, Any]) -> Dict[str, Any]:
    body: Dict[str, Any] = {
        "map_id": str(snap.get("map_id") or ""),
        "stations": snap.get("stations") if isinstance(snap.get("stations"), list) else [],
    }
    for key in ("nodes", "edges"):
        rows = snap.get(key)
        if isinstance(rows, list):
            body[key] = rows
    revision = str(snap.get("occupancy_revision") or "").strip()
    if revision:
        body["occupancy_revision"] = revision
    # 底盘图的修改时间指纹。改了点位/连线它会变，用来确认 nav 拉的是不是最新那份。
    map_revision = str(snap.get("map_revision") or "").strip()
    if map_revision:
        body["map_revision"] = map_revision
    return body


def _load_map_ok(
    map_id: str,
    snap: Dict[str, Any],
    adapter: Any,
    stations: Optional[list] = None,
    occupancy_id: str = "",
) -> Dict[str, Any]:
    rows = stations if isinstance(stations, list) and stations else (
        snap.get("stations") if isinstance(snap.get("stations"), list) else []
    )
    body: Dict[str, Any] = {
        "accepted": True,
        "map_id": str(map_id or snap.get("map_id") or ""),
        "stations": rows,
    }
    getter = getattr(adapter, "occupancy", None)
    if callable(getter):
        lookup = str(occupancy_id or map_id or snap.get("map_id") or "")
        try:
            grid = maybe_occupancy(getter(lookup))
        except Exception as exc:
            LOGGER.warning("occupancy unavailable: map_id=%s error=%s", lookup, exc)
            grid = None
        if grid:
            body["occupancy"] = grid
    return body


def _switch_pose_body(pose: Any) -> Any:
    if pose is None:
        return None
    if not isinstance(pose, dict):
        return "initial_pose must be an object"
    try:
        x = _finite_number(pose.get("x"), "x")
        y = _finite_number(pose.get("y"), "y")
        yaw = _finite_number(pose.get("yaw"), "yaw")
    except ValueError as exc:
        return str(exc)
    if yaw < -math.pi or yaw >= math.pi:
        return "yaw must be within [-pi, pi)"
    return {"x": x, "y": y, "yaw": yaw}


def _check_station_poses(stations: List[Any]) -> None:
    for row in stations:
        if not isinstance(row, dict):
            raise ValueError("station must be an object")
        if not str(row.get("station_id") or row.get("vendor_id") or row.get("name") or "").strip():
            raise ValueError("station_id is required")
        for key in ("x", "y"):
            _finite_number(row.get(key), key)
        yaw = _finite_number(row.get("yaw") or 0.0, "yaw")
        if yaw < -math.pi or yaw >= math.pi:
            raise ValueError("yaw must be within [-pi, pi)")


def _finite_number(value: Any, name: str) -> float:
    try:
        number = float(value)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"{name} must be a finite number") from exc
    if not math.isfinite(number):
        raise ValueError(f"{name} must be a finite number")
    return number


def snapshot_id(vendor_name: str) -> str:
    return str(uuid.uuid5(_MAP_ID_NS, str(vendor_name or "").strip()))


def _current_bundle(adapter: Any, snap: Dict[str, Any]) -> Dict[str, Any]:
    bundle = getattr(adapter, "current_map_bundle", None)
    if callable(bundle):
        try:
            loaded = bundle()
        except Exception as exc:
            LOGGER.warning("current map bundle failed: %s", exc)
            loaded = None
        if isinstance(loaded, dict):
            stations = loaded.get("stations") if isinstance(loaded.get("stations"), list) else []
            edges = loaded.get("edges") if isinstance(loaded.get("edges"), list) else []
            return {"stations": stations, "edges": edges}
    stations = []
    for row in snap.get("stations") or []:
        if not isinstance(row, dict):
            continue
        station_id = str(row.get("station_id") or row.get("name") or "")
        stations.append(
            {
                "station_id": station_id,
                "name": str(row.get("name") or station_id),
                "vendor_id": str(row.get("vendor_id") or ""),
                "x": row.get("x"),
                "y": row.get("y"),
                "yaw": row.get("yaw"),
                "aliases": list(row.get("aliases") or []),
            }
        )
    edges = snap.get("edges") if isinstance(snap.get("edges"), list) else []
    return {"stations": stations, "edges": edges}


def _straight_edges(edges: List[Any], stations: List[Dict[str, Any]]) -> List[Dict[str, Any]]:
    by_vendor = {
        str(row.get("vendor_id") or ""): str(row.get("station_id") or "")
        for row in stations
        if str(row.get("vendor_id") or "")
    }
    out: List[Dict[str, Any]] = []
    for edge in edges:
        if not isinstance(edge, dict):
            continue
        start = by_vendor.get(str(edge.get("s_node") or ""))
        end = by_vendor.get(str(edge.get("e_node") or ""))
        if not start or not end:
            continue
        direction = edge.get("robot_direction")
        forward = "backward" if direction == 2 or edge.get("is_back_edge") else "forward"
        out.append(
            {
                "edge_id": str(edge.get("id") or ""),
                "start_station_id": start,
                "end_station_id": end,
                "forward_mode": forward,
                "reverse_mode": "backward" if forward == "forward" else "forward",
            }
        )
    return out


def _catalog_names(adapter: Any, current_name: str) -> List[str]:
    names: List[str] = []
    lister = getattr(adapter, "list_map_names", None)
    if callable(lister):
        try:
            listed = lister()
        except Exception as exc:
            LOGGER.warning("map catalog list failed: %s", exc)
            listed = []
        if isinstance(listed, list):
            for item in listed:
                name = str(item or "").strip()
                if name and name not in names:
                    names.append(name)
    if current_name and current_name not in names:
        names.insert(0, current_name)
    return names


def build_adapter(config: Dict[str, Any]) -> Any:
    name = str(config.get("adapter") or "agibot").strip().lower()
    if name == "fake":
        return FakeNavigationAdapter()
    if name == "agibot":
        from navigation.adapters.agibot import AgibotNavigationAdapter
        return AgibotNavigationAdapter(config)
    raise ValueError(f"unknown navigation adapter: {name}")


def _validate_context(body: Dict[str, Any]) -> Optional[Dict[str, Any]]:
    for key in _REQUIRED_CONTEXT:
        if body.get(key) in (None, ""):
            return _rejected("NAVIGATION_INVALID_REQUEST", f"{key} is required")
    try:
        timeout = float(body.get("timeout_sec"))
    except (TypeError, ValueError):
        return _rejected("NAVIGATION_INVALID_REQUEST", "timeout_sec must be > 0")
    if not math.isfinite(timeout) or timeout <= 0:
        return _rejected("NAVIGATION_INVALID_REQUEST", "timeout_sec must be > 0")
    return None


def _want_switch(body: Dict[str, Any]) -> Optional[bool]:
    if "switch" not in body or body.get("switch") is None:
        return False
    value = body.get("switch")
    if isinstance(value, bool):
        return value
    if isinstance(value, (int, float)) and not isinstance(value, bool) and value in (0, 1):
        return bool(int(value))
    if isinstance(value, str):
        token = value.strip().lower()
        if token in {"1", "true", "yes"}:
            return True
        if token in {"0", "false", "no", ""}:
            return False
    return None


def _switch_pose(snap: Dict[str, Any]) -> Optional[tuple]:
    pos = snap.get("position") if isinstance(snap.get("position"), dict) else None
    if not pos or "x" not in pos or "y" not in pos:
        return None
    try:
        return (float(pos["x"]), float(pos["y"]), float(pos.get("yaw") or 0.0))
    except (TypeError, ValueError):
        return None


def _compose_pose(base: Dict[str, Any], relative: Dict[str, Any]) -> Optional[Dict[str, float]]:
    # 平面 SE2：T_out = T_base * T_relative。用于建图结束后估算原图位姿。
    try:
        x0 = float(base["x"])
        y0 = float(base["y"])
        yaw0 = float(base.get("yaw") or 0.0)
        dx = float(relative["x"])
        dy = float(relative["y"])
        dyaw = float(relative.get("yaw") or 0.0)
    except (KeyError, TypeError, ValueError):
        return None
    cos_y = math.cos(yaw0)
    sin_y = math.sin(yaw0)
    return {
        "x": x0 + cos_y * dx - sin_y * dy,
        "y": y0 + sin_y * dx + cos_y * dy,
        "yaw": yaw0 + dyaw,
    }


def _positive(value: Any, default: float) -> float:
    try:
        number = float(value)
    except (TypeError, ValueError):
        return default
    return number if number > 0 else default


def _rejected(error_code: str, message: str) -> Dict[str, Any]:
    # 调用方仍收到 HTTP 200，靠 accepted=false 判断没发车。
    return {
        "accepted": False,
        "terminal_state": "REJECTED",
        "error_code": error_code,
        "message": message,
    }


def _record_rejection(store: RequestStore, result: Dict[str, Any], body: Dict[str, Any], digest: str) -> Dict[str, Any]:
    """把「没发出去」的请求也留一条终态记录。

    以前预占失败直接 return，这条 request_id 根本没进 sqlite。工作台那边
    拿着 request_id 轮询 /status/{id}，拿到 NAVIGATION_UNKNOWN_REQUEST，就
    一直显示"没有这次操作"，永远等不到真实失败原因（2026-12-02 18:27 现场：
    多次"待确认·没有这次操作"，实际原因是底盘报"规划器算不出路径"）。
    """
    if not isinstance(result, dict) or result.get("accepted") is not False:
        return result
    request_id = str(body.get("request_id") or "")
    key = str(body.get("idempotency_key") or "")
    if not request_id or not key:
        return result
    record = {
        "accepted": False, "request_id": request_id,
        "task_id": str(body.get("task_id") or ""), "station_id": str(body.get("station_id") or ""),
        "idempotency_key": key,
        "state": "FAILED", "terminal_state": "FAILED",
        "error_code": str(result.get("error_code") or "NAVIGATION_REJECTED"),
        "message": str(result.get("message") or ""), "evidence": None,
        "dispatch_phase": "TERMINAL",
    }
    try:
        store.insert(record, digest)
        store.save(record, "TERMINAL")
    except Exception as exc:  # 记不下来不能反过来把请求判死
        LOGGER.warning("rejected request not recorded: %s", exc)
    return record
