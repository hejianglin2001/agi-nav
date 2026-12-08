"""智元（AgiBot GDK）Adapter：把搬进 nav 的 GDK 层接到 Adapter 合同上。

分层（适配器只做合同翻译，不和运行时互相 import）：

    nav :8001  NavigationService      ← 幂等、请求持久化、状态机、HTTP 契约
                   │
                   ▼
    adapters/agibot.py                ← 本文件：只做「合同 ↔ 厂家」翻译
                   │
                   ▼
    agibot_runtime/                   ← 搬自 nav_hmi 的 GDK 实现
                                         调度 / 二次微调 / 避障 / 建图 / 定位

几条智元必须如此的地方：

  · **goto 阻塞到终态**。nav_hmi 的 `_goto` 只等到「任务真起来了」（约 5s），
    到点判定在后台的到点监控里。nav 的合同要求 goto 返回时已经知道结局，
    所以这里发车后自己收敛：等到点监控的结构化结果 / 任务终态 / timeout_sec。
  · **被挡住会自动重发**。厂家规划器报 No valid path 后 BT 重试几次就判失败，
    人走开车不动。nav_hmi 在后台重发同一个点（resume 配置）。这里把它算作
    「还没到终态」，继续等；重试线程退出（`_retry["done"]`）才算失败。
  · **GDK 是进程内单例**。所有调用都走 runtime.call()，和网页 8877 共用一把锁，
    不能另起进程再 gdk_init 一次。
"""

from __future__ import annotations

import logging
import math
import threading
import time
from typing import Any, Dict, List, Optional, Tuple

LOGGER = logging.getLogger(__name__)


def raw_grid_payload(grid: Any) -> Optional[Dict[str, Any]]:
    """8877 取到的栅格：格子原值，外加宽高、分辨率、原点。"""
    if not isinstance(grid, dict) or not grid.get("data"):
        return None
    try:
        width = int(grid["w"])
        height = int(grid["h"])
        resolution = float(grid["res"])
        origin = {"x": float(grid["ox"]), "y": float(grid["oy"])}
        data = [int(value) for value in grid["data"]]
    except (KeyError, TypeError, ValueError):
        return None
    if width <= 0 or height <= 0 or resolution <= 0 or len(data) != width * height:
        return None
    return {
        "width": width,
        "height": height,
        "resolution": resolution,
        "origin": origin,
        "data": data,
    }


def station_at(position: Any, stations: Any, tol: float) -> str:
    """当前位姿落在哪个点上。容差内取最近的；没有就返回空。"""
    if not isinstance(position, dict):
        return ""
    try:
        x = float(position["x"])
        y = float(position["y"])
        limit = float(tol)
    except (KeyError, TypeError, ValueError):
        return ""
    if not math.isfinite(x) or not math.isfinite(y) or not math.isfinite(limit) or limit < 0:
        return ""
    best = ""
    best_d = limit
    for row in stations or []:
        if not isinstance(row, dict):
            continue
        try:
            dist = math.hypot(x - float(row["x"]), y - float(row["y"]))
        except (KeyError, TypeError, ValueError):
            continue
        if not math.isfinite(dist) or dist > best_d:
            continue
        best_d = dist
        best = str(row.get("station_id") or "")
    return best

_TERMINAL = {"SUCCEEDED", "FAILED", "CANCELLED", "TIMED_OUT", "REJECTED"}
# 官方任务「在跑」的状态码。9 是空闲、7/8 是结束（7 好 8 坏）。
_RUNNING_TASK_STATES = (1, 2, 3, 4, 5, 6)
# snapshot 缓存：/state 每秒会被问好几次，每次全量问 GDK 会把锁占满。
_SNAPSHOT_TTL = 0.2
# 工作台读数（/navigation/view 的 navigation 块）缓存。页面 1s 轮询一次，
# 每轮都抢 GDK 主锁会和 /state 互相挤。刷新走后台单飞，所以这里给 0.5s：
# 点云/重定位终态的可见延迟基本等于这个值。
_EXTRAS_TTL = 0.5
# 建图保存等底盘写完栅格的最长时间（实测 15~20 秒）。
_MAPPING_SAVE_WAIT = 25.0
# 底盘地图目录缓存：/maps、/maps/{id} 每次都要问 GDK，工作台几秒就轮一遍。
_MAP_LIST_TTL = 3.0
# 站点表缓存。**一次刷新要拉整张栅格**（GDK 的 GetMap 没有"只要点位"的接口，
# MapInfo 必然带回 1.4MB 的 grid_map），而这份数据是由厂家 quark_navigation 进程
# 序列化出来的 —— 它和我们在同一组核心（cpus 1-2）上跑控制环。
# 实测每 3 秒拉一次，我们这边 aorta DDS 线程常态占 12% 一个核；现场表现为
# "行驶中途轮子犹豫"。点表只在改点/切图时变，而这些动作都会显式作废缓存，
# 所以这里按"兜底刷新"给：10 秒。
_STATION_TABLE_TTL = 10.0


def _rejected(error_code: str, message: str) -> Dict[str, Any]:
    # 和 service._rejected 同形：HTTP 200 + accepted=false，不发车。
    return {
        "accepted": False,
        "terminal_state": "REJECTED",
        "error_code": error_code,
        "message": message,
    }


class AgibotNavigationAdapter:
    """智元底盘。一个进程只有一个实例（GDK 是单例）。"""

    # 建图会话由厂家自己管：没有 sys_state 12/13 可轮询，图号也由底盘分配。
    # service 见到这个标记就走 _drawing_delegate，建图会话由适配器自己跑完。
    drawing_blocking = True

    # 智元没有 MATRIX/FMS 地图包：export/upload/import/save 一律明确拒绝。
    # 智元地图在底盘自己的库里，没有外接地图包。
    fms_map_packages = False

    def __init__(self, config: Dict[str, Any], *, runtime: Any = None) -> None:
        self._config = config if isinstance(config, dict) else {}
        agi = self._config.get("agibot")
        self._cfg: Dict[str, Any] = agi if isinstance(agi, dict) else {}
        # 立体点云可视化总开关（agibot.viz.enabled，默认开）。必须在这里设：
        # runtime 是懒初始化的，点云订阅在它 _init_once 里才建。
        try:
            from navigation.agibot_runtime import viz as agi_viz

            viz_cfg = self._cfg.get("viz") or {}
            agi_viz.set_enabled(bool(viz_cfg.get("enabled", True)))
            # 代价图的高度带/山包半径现场可调：config/navigation.json 的
            # agibot.viz.costmap。天花板太高就压 z_max，山包太胖就减 inflate。
            cost_cfg = viz_cfg.get("costmap")
            if isinstance(cost_cfg, dict):
                agi_viz.set_options(**cost_cfg)
        except Exception:
            pass
        # runtime 可注入：unit test 用假 GDK，不碰 DDS。
        self._rt = runtime
        self._lock = threading.Lock()
        self._nav_state = ""
        self._snap = {"at": 0.0, "value": {}}
        self._rev = {"map": "", "at": 0.0, "value": ""}
        self._battery = {"at": 0.0, "value": {}}
        self._extras = {"at": 0.0, "value": {}}
        self._extras_busy = False
        self._extras_next = 0.0
        self._map_names = {"at": 0.0, "value": []}
        self._table = {"at": 0.0, "value": {}}
        self._cancel = threading.Event()
        self._goto_lock = threading.Lock()
        LOGGER.info(
            "agibot adapter: mode=%s web=%s",
            "gd" if runtime is not None else "gdk",
            bool((self._cfg.get("web") or {}).get("enabled", True)),
        )

    # ------------------------------------------------------------ 运行时
    def _runtime(self):
        """懒加载：dev 机上没有 agibot_gdk，构造适配器不能失败。"""
        if self._rt is not None:
            return self._rt
        from navigation.agibot_runtime import runtime as rt

        rt.init()
        err = rt.error()
        if err:
            raise RuntimeError(f"GDK 初始化失败：{err}")
        self._rt = rt
        return rt

    def _call(self, fn):
        return self._runtime().call(fn)

    def _call_soft(self, fn, wait: float = 0.6):
        """拿不到锁就返回 None，别让 /state 跟着发车一起卡住。"""
        rt = self._runtime()
        lock = getattr(getattr(rt, "state", None), "_lock", None)
        if lock is None:
            # 测试/替代 runtime 没有主锁：直接调，语义等价。
            return fn()
        if not lock.acquire(timeout=wait):
            return None
        try:
            return fn()
        finally:
            lock.release()

    def _call_teleop(self, fn):
        """遥控 twist 快路径：走独立锁，不跟 /state、取图抢 GDK 主锁。

        8877 的 /api/teleop 早就是这么分的，8001 之前一律 `_call`：twist 每 50ms
        一发，每发都占主锁，工作台一边拖方向一边读图，就被自己的遥控挤住。
        """
        return self._runtime().call_teleop(fn)

    def close(self) -> None:
        # 不主动停底盘：进程退出时正在跑的任务由厂家自己收尾，和 nav_hmi 一致。
        pass

    # ------------------------------------------------------------ 就绪
    def ready(self) -> bool:
        return bool(self._view().get("ready"))

    # ------------------------------------------------------------ 站点表
    def _station_table(self) -> Dict[str, Any]:
        """当前模式的站点表（带 1 秒缓存）。

        每次都要问两次 GDK（get_curr_map + get_map），而 /state 每 0.2 秒就重建
        一次快照，全在抢主锁——底盘一忙，取图/视图就一起变慢。点位、切图这些
        会改表的地方在 work() 里主动清缓存。
        """
        now = time.time()
        with self._lock:
            cached = dict(self._table["value"] or {})
            if cached and now - float(self._table["at"] or 0.0) < _STATION_TABLE_TTL:
                return cached
        table = self._station_table_load()
        with self._lock:
            self._table.update(at=now, value=table)
        return table

    def _station_table_load(self) -> Dict[str, Any]:
        """当前模式的站点表。普通模式是引导点，高精度模式是 tagloc 点位。

        两种模式的点位库是两套、id 会重号，所以 mode 必须跟着表一起走。
        站点 id 统一是**点位数字 id 的字符串**，点位名同时当别名（见 nav 的
        station_id 约定）。
        """
        st = self._runtime().state
        from navigation.agibot_runtime.motion import navigation as nav

        mode = nav.nav_mode()
        if mode.get("precision"):
            from navigation.agibot_runtime.pose import hdslam

            meta = hdslam.hd_map_state()
            rows = []
            for point in (st._hd_points["value"] or []):
                rows.append(
                    {
                        "station_id": str(point["id"]),
                        "name": str(point.get("name") or ""),
                        "type": int(point.get("type") or 0),
                        "vendor_id": str(point["id"]),
                        "x": round(float(point["x"]), 4),
                        "y": round(float(point["y"]), 4),
                        "yaw": round(float(point.get("yaw") or 0.0), 4),
                    }
                )
            return {"mode": "precision", "map_id": str(meta.get("id") or ""), "stations": rows}

        from navigation.agibot_runtime.map import maps as maps_mod

        current = st._maps.get_curr_map()
        info = st._maps.get_map(int(current.id))
        rows = []
        for point in maps_mod._points(info):
            rows.append(
                {
                    "station_id": str(point["id"]),
                    "name": str(point.get("name") or ""),
                    "type": int(point.get("type") or 0),
                    "vendor_id": str(point["id"]),
                    "x": round(float(point.get("x") or 0.0), 4),
                    "y": round(float(point.get("y") or 0.0), 4),
                    "yaw": round(float(point.get("yaw") or 0.0), 4),
                }
            )
        return {"mode": "normal", "map_id": str(current.id), "stations": rows}

    def _resolve_station(self, station_id: str, table: Optional[Dict[str, Any]] = None) -> Tuple[Optional[int], str]:
        """station_id → 点位 id。数字 id 和点位名都认（名字忽略大小写）。"""
        table = table if table is not None else self._station_table()
        rows = table.get("stations") or []
        want = str(station_id).strip()
        if not want:
            return None, "缺少 station_id"
        for item in rows:
            if item["station_id"] == want:
                return int(item["station_id"]), str(item.get("name") or "")
        for item in rows:
            if (item.get("name") or "") == want:
                return int(item["station_id"]), str(item.get("name") or "")
        low = want.lower()
        hits = [item for item in rows if (item.get("name") or "").lower() == low]
        if len(hits) == 1:
            return int(hits[0]["station_id"]), str(hits[0].get("name") or "")
        names = ", ".join((i.get("name") or i["station_id"]) for i in rows) or "无"
        return None, "当前%s图上没有站点 %r（现有：%s）" % (
            "高精度" if table.get("mode") == "precision" else "", want, names)

    def known_station(self, station_id: str) -> bool:
        try:
            point_id, _name = self._call(lambda: self._resolve_station(station_id))
        except Exception as exc:
            LOGGER.warning("agibot station lookup failed: %s", exc)
            return False
        return point_id is not None

    def current_map_bundle(self) -> Dict[str, Any]:
        table = self._call(self._station_table)
        return {"stations": table.get("stations") or [], "edges": []}

    # ------------------------------------------------------------ 状态汇总
    def _view(self) -> Dict[str, Any]:
        """/state 的原料。带 0.2s 缓存，拿不到锁就退回上一份。

        `_build_view` 里全是 GDK 调用，底盘没定上位时单次要 1~2 秒。等锁最多
        0.5 秒（以前 2 秒）：等不到就回旧快照并标 stale，别让 /navigation/view
        跟着一起挂住。
        """
        now = time.time()
        with self._lock:
            if now - self._snap["at"] < _SNAPSHOT_TTL and self._snap["value"]:
                return dict(self._snap["value"])
        try:
            value = self._call_soft(self._build_view, wait=0.5)
        except Exception as exc:
            LOGGER.warning("agibot snapshot failed: %s", exc)
            value = None
        if value is None:
            with self._lock:
                cached = dict(self._snap["value"] or {})
            cached["stale"] = True
            return cached
        with self._lock:
            self._snap.update(at=time.time(), value=value)
        return dict(value)

    def _build_view(self) -> Dict[str, Any]:
        """必须在 GDK 主锁里跑。"""
        rt = self._runtime()
        st = rt.state
        from navigation.agibot_runtime.motion import navigation as nav
        from navigation.agibot_runtime.pose import frames, hdslam

        mode = nav.nav_mode()
        precision = bool(mode.get("precision"))
        task = frames._task()

        if precision:
            raw = dict(st._hd_pose)
            fresh = bool(raw.get("ok")) and time.time() - float(raw.get("at") or 0) <= 3.0
            try:
                localized = bool(hdslam.hd_localized()) and fresh
            except Exception:
                localized = False
            pose = {"ok": fresh, "localized": localized}
            if fresh:
                pose.update(x=float(raw["x"]), y=float(raw["y"]),
                            yaw=float(raw.get("yaw") or 0.0))
            ready = bool(pose.get("ok")) and bool(pose.get("localized"))
            not_ready = "高精度没有定位（先在网页上完成重定位）"
        else:
            loc = frames._loc()
            pose = frames.pose()
            ready = bool(loc.get("ok")) and bool(pose.get("ok"))
            not_ready = "未定位"

        try:
            table = self._station_table()
        except Exception as exc:
            LOGGER.warning("agibot station table failed: %s", exc)
            table = {"mode": "precision" if precision else "normal", "map_id": "", "stations": []}

        position = None
        if pose.get("ok"):
            position = {
                "x": round(float(pose["x"]), 4),
                "y": round(float(pose["y"]), 4),
                "yaw": round(float(pose.get("yaw") or 0.0), 4),
            }

        return {
            "ready": ready,
            "not_ready": "" if ready else not_ready,
            "mode": table.get("mode") or "normal",
            "map_id": str(table.get("map_id") or ""),
            "stations": table.get("stations") or [],
            "position": position,
            "task": {
                "type": int(task.get("type") or 0),
                "state": int(task.get("state") or 0),
                "message": str(task.get("message") or ""),
                "stale": bool(task.get("stale")),
            },
        }

    def _arrive_tol(self, mode: Any) -> float:
        from navigation.agibot_runtime import config as agi_cfg

        if mode == "precision":
            return float(agi_cfg.HD_ARRIVE_XY)
        return float(agi_cfg.ARRIVE_XY)

    def snapshot(self) -> Dict[str, Any]:
        view = self._view()
        nav_state = self._nav_state or ""
        if not view.get("ready"):
            nav_state = "UNREADY"
        elif int((view.get("task") or {}).get("type") or 0) == 1 and \
                int((view.get("task") or {}).get("state") or 0) in _RUNNING_TASK_STATES:
            nav_state = "NAVIGATING"
        elif not nav_state:
            nav_state = "IDLE"
        out: Dict[str, Any] = {
            "ready": bool(view.get("ready")),
            "nav_state": nav_state,
            "station_id": station_at(
                view.get("position"), view.get("stations"), self._arrive_tol(view.get("mode")),
            ),
            "map_id": str(view.get("map_id") or ""),
            "stations": view.get("stations") or [],
            "nodes": [],
            "edges": [],
        }
        if view.get("position"):
            out["position"] = dict(view["position"])
        revision = self._occupancy_revision(str(view.get("map_id") or ""))
        if revision:
            out["occupancy_revision"] = revision
        out.update(self._osd(view))
        return out

    def _osd(self, view: Dict[str, Any]) -> Dict[str, Any]:
        """battery / chassis_status。"""
        out: Dict[str, Any] = {}
        battery = self._battery_osd()
        if battery:
            out["battery"] = battery
        task = view.get("task") or {}
        stopped = int(task.get("state") or 0) == 9
        if int(task.get("type") or 0) != 3:
            stopped = stopped or int(task.get("state") or 0) in (0, 7, 8, 9)
        if view.get("ready") is False or task:
            out["chassis_status"] = {
                "state": ("moving" if int(task.get("type") or 0) in (1, 3)
                          and int(task.get("state") or 0) in _RUNNING_TASK_STATES else
                          "idle" if stopped else "moving"),
                "motion": {
                    "stopped": bool(stopped),
                    "task_type": int(task.get("type") or 0),
                    "task_state": int(task.get("state") or 0),
                },
            }
        return out

    def _battery_osd(self) -> Dict[str, Any]:
        """电量。GDK 走 ChassisPowerState.battery_states，读一次缓存 10s（这调用会阻塞）。

        用 soft 锁：底盘没定位/受限时 `get_chassis_power_state()` 会卡好几秒，
        它曾经把 /state 拖到 14 秒（工作台因此一直转圈）。拿不到锁就先给上一次
        的电量，宁可少一个字段也别堵住整个状态查询。
        """
        now = time.time()
        with self._lock:
            if now - self._battery["at"] < 10.0:
                return dict(self._battery["value"])
        try:
            rt = self._runtime()
            power = self._call_soft(lambda: rt.state._robot.get_chassis_power_state(), wait=0.8)
            if power is None:
                with self._lock:
                    return dict(self._battery["value"])
            cells = list(getattr(power, "battery_states", []) or [])
            if not cells:
                value: Dict[str, Any] = {}
            else:
                soc = [float(getattr(c, "battery_soc", 0) or 0) for c in cells]
                volt = [float(getattr(c, "battery_output_voltage", 0) or 0) for c in cells]
                temp = [float(getattr(c, "battery_temperature", 0) or 0) for c in cells]
                charging = any(int(getattr(c, "battery_charging_status", 0) or 0) == 1 for c in cells)
                value = {
                    "capacity_percent": round(sum(soc) / len(soc), 1),
                    "voltage": round(sum(volt) / len(volt), 2),
                    "temperature": round(sum(temp) / len(temp), 1),
                    "charging": charging,
                }
        except Exception as exc:
            LOGGER.debug("agibot battery unavailable: %s", exc)
            value = {}
        with self._lock:
            self._battery.update(at=time.time(), value=value)
        return dict(value)

    def _occupancy(self, map_id: str) -> Optional[Dict[str, Any]]:
        """普通模式的静态栅格。高精度模式没有这套，回 None。"""
        try:
            view = self._view()
        except Exception:
            return None
        if view.get("mode") == "precision":
            return None
        key = str(map_id or view.get("map_id") or "")
        if not key:
            return None
        try:
            from navigation.agibot_runtime.map.points import _grid_of

            # 底盘只认数字图号，快照编号(UUID)在这里没有意义，直接回 None。
            try:
                chassis_id = int(key)
            except (TypeError, ValueError):
                return None
            # soft 锁：栅格 20s 过期一次，每次都是整张图的 GDK 读；主锁被保存/发车
            # 占着时别让 /state 跟着等，回上一次的指纹就行。
            grid = self._call_soft(lambda: _grid_of(chassis_id), wait=1.0)
        except Exception as exc:
            LOGGER.debug("agibot grid unavailable: map=%s err=%s", key, exc)
            return None
        if not grid or not grid.get("data"):
            return None
        # GDK 栅格：0 空闲 / >=50 占用 / 其余未知 → ROS OccupancyGrid 的 0/100/-1。
        data = [0 if v == 0 else (100 if v >= 50 else -1) for v in grid["data"]]
        return {
            "width": int(grid["w"]),
            "height": int(grid["h"]),
            "resolution": float(grid["res"]),
            "origin": {"x": float(grid["ox"]), "y": float(grid["oy"])},
            "data": data,
        }

    def occupancy(self, map_id: str = "") -> Optional[Dict[str, Any]]:
        return self._occupancy(map_id)

    def raw_grid(self, map_id: str = "") -> Optional[Dict[str, Any]]:
        """只读。复用 8877 的 `_grid_of`，不把 0/100/255 收成占用三值。"""
        try:
            view = self._view()
        except Exception:
            return None
        if view.get("mode") == "precision":
            return None
        key = str(map_id or view.get("map_id") or "")
        if not key:
            return None
        try:
            from navigation.agibot_runtime.map.points import _grid_of

            # 底盘只认数字图号。工作台传的是 /navigation/maps 里的快照编号（UUID），
            # 以前直接 int(key) 抛异常、整条路由 404（日志里保存完读图一直 404）。
            # 快照编号的解析在 service.map_grid 里做；到这里还不是数字就说明解析不出来，
            # 宁可不给图也别把"当前图"的栅格当成别的图返回（那会画错图）。
            try:
                chassis_id = int(key)
            except (TypeError, ValueError):
                LOGGER.debug("agibot raw grid: map id not numeric map=%s", key)
                return None
            if chassis_id <= 0:
                return None
            # 取图是工作台打开底图的必经之路：主锁被保存/发车占着时最多等 5 秒，
            # 别无限期挂住（以前能挂到 http 超时）。
            grid = self._call_soft(lambda: _grid_of(chassis_id), wait=5.0)
        except Exception as exc:
            LOGGER.debug("agibot raw grid unavailable: map=%s err=%s", key, exc)
            return None
        body = raw_grid_payload(grid)
        if body is None:
            return None
        body["map_id"] = key
        return body

    def _persist_local_map(self, map_id: str, stations: Optional[List[Dict[str, Any]]] = None,
                           *, pull_occupancy: bool = True) -> Dict[str, Any]:
        """把当前图落到 nav/maps/，刷新后能在 maps/ 看见文件。

        真源仍是底盘 `/data/dlb/dlb.db`；这里只是本地缓存，方便排查 / Gateway 拉栅格。
        文件名用底盘图号（如 `187.json`、`187.occupancy.json`）。
        """
        from navigation.unified_map import maps_dir, write_map, write_occupancy

        mid = str(map_id or "").strip()
        out: Dict[str, Any] = {"map_id": mid, "saved": False}
        if not mid:
            return out
        directory = maps_dir(self._config)
        if stations is not None:
            try:
                write_map(directory, {
                    "map_id": mid,
                    "stations": [
                        {
                            "station_id": str(s.get("station_id") or ""),
                            "vendor_id": str(s.get("vendor_id") or s.get("station_id") or ""),
                            "x": float(s.get("x") or 0.0),
                            "y": float(s.get("y") or 0.0),
                            "yaw": float(s.get("yaw") or 0.0),
                        }
                        for s in stations
                        if str(s.get("station_id") or "").strip()
                    ],
                })
                out["stations_file"] = f"{mid}.json"
                out["saved"] = True
            except Exception as exc:
                LOGGER.warning("agibot stations not saved to maps/: %s", exc)
                out["stations_error"] = str(exc)
        if pull_occupancy:
            try:
                grid = self._occupancy(mid)
                if grid:
                    write_occupancy(directory, mid, grid)
                    out["occupancy_file"] = f"{mid}.occupancy.json"
                    out["occupancy_cells"] = len(grid.get("data") or [])
                    out["saved"] = True
            except Exception as exc:
                LOGGER.warning("agibot occupancy not saved to maps/: %s", exc)
                out["occupancy_error"] = str(exc)
        return out

    def _occupancy_revision(self, map_id: str) -> str:
        # 指纹要算整张栅格，很贵：同一张图 5s 内不重算。
        now = time.time()
        with self._lock:
            cached = dict(self._rev)
        if cached["map"] == map_id and now - cached["at"] < 5.0:
            return str(cached["value"] or "")
        grid = self._occupancy(map_id)
        from navigation.occupancy import occupancy_revision

        value = occupancy_revision(grid) if grid else ""
        with self._lock:
            self._rev.update(map=map_id, at=now, value=value)
        return value

    def refresh_stations(self, pull_occupancy: bool = False, adopt_map: bool = False) -> Dict[str, Any]:
        """读底盘点位表，并缓存到 nav/maps/<图号>.json（+ occupancy）。

        改完图、或想在磁盘上看到图，就打这个口。真源在 dlb.db，maps/ 是副本。
        """
        del adopt_map
        table = self._call(self._station_table)
        mid = str(table.get("map_id") or "")
        stations = table.get("stations") or []
        # 刚切图/刚保存完，目录可能多了一张图：让 list_map_names 的缓存立刻失效。
        with self._lock:
            self._map_names["at"] = 0.0
            self._table["at"] = 0.0
        # HTTP /refresh_stations 常带 pull_occupancy=False；智元这边默认也落栅格，
        # 否则 maps/ 永远只有站点、看不到图。
        cache = self._persist_local_map(mid, stations, pull_occupancy=True)
        return {
            "accepted": True,
            "map_id": mid,
            "mode": table.get("mode"),
            "stations": stations,
            "local_cache": cache,
        }

    def list_map_names(self) -> List[str]:
        """底盘地图目录里的图名。智元的地图主键是数字 id，这里回 id 字符串。

        带几秒缓存：`/maps`、`/maps/{id}`、`/navigation/maps` 都要用，工作台几秒
        就轮一遍，每次都问 GDK `get_all_map` 会把主锁占满（取图慢的一半在这）。
        """
        now = time.time()
        with self._lock:
            cached = list(self._map_names["value"] or [])
            fresh = now - self._map_names["at"] < _MAP_LIST_TTL
        if fresh and cached:
            return cached
        try:
            listing = self._call(lambda: self._runtime().state._maps.get_all_map())
        except Exception as exc:
            LOGGER.warning("agibot map list failed: %s", exc)
            return cached
        names: List[str] = []
        for item in listing or []:
            name = str(getattr(item, "id", "") or "").strip()
            if name and name not in names:
                names.append(name)
        current = str(self._view().get("map_id") or "")
        if current and current not in names:
            names.insert(0, current)
        with self._lock:
            self._map_names.update(at=now, value=list(names))
        return names

    # ------------------------------------------------------------ 工作台（8877 同一套动作）
    def work(self, op: str, body: Dict[str, Any]) -> Dict[str, Any]:
        """工作台的 /navigation/work。

        动作直接转发 8877 网页的 `api.work`，不另写一份——两边行为必须一致，
        否则同一张图上网页能改点、工作台改不了，现场没法排查。
        """
        if op == "mapping" and str((body or {}).get("action") or "").strip().lower() == "save":
            # 保存这条路要等底盘写完栅格，单独实现；其余照旧转发 api.work。
            return self._mapping_save(body)
        from navigation.agibot_runtime import api

        out = self._call(lambda: api.work(op, body))
        if op in ("point", "point_edit", "point_remove", "switch", "remove_map",
                  "mapping", "nav_mode"):
            # 点位、图、模式任一变，站点表缓存立刻作废，否则工作台改完点读到的是旧表。
            with self._lock:
                self._table["at"] = 0.0
                self._map_names["at"] = 0.0
        if op in ("switch", "remove_map", "mapping"):
            # 换图/删图/建图收尾后栅格也变了；20 秒的缓存不清就会画出上一张图。
            try:
                from navigation.agibot_runtime.map import points

                points.invalidate_grid_cache()
            except Exception:
                pass
        return out

    def _mapping_save(self, body: Dict[str, Any]) -> Dict[str, Any]:
        """建图保存：stop_mapping 之后要等底盘把栅格写完才算真的存下。

        底盘 stop_mapping 到 slam_state 归 0 实测要 15~20 秒（写整张栅格）。
        以前只在锁里等 1.5 秒就返回 slam_state=1，调用方以为没存成功只能再点
        一次保存——现场感受就是"保存要半天"（两次加起来约 25 秒）。
        现在齐活前不返回；而且这段等待放在 GDK 主锁**外面**，保存期间取图、
        /navigation/view 还能照常响应。
        """
        from navigation.agibot_runtime.base.trace import _trace
        from navigation.agibot_runtime.map import mapping

        # 不走 api.work：它只对 mapping 做一次转发 + 打日志，这里自己调少拉一层
        # （api 还会连带 import 高精度定位那套，测试机上没有厂家依赖）。
        out = self._call(lambda: mapping._mapping("save"))
        _trace("work mapping action=save out=%s" % (out,))
        out = self._await_mapping_saved(out)
        # 先把所有跟"上一张图"有关的缓存作废：工作台拿到响应就会读新图，
        # 栅格缓存还是 20 秒前的旧值的话，画出来就是保存前那张。
        self._invalidate_map_caches()
        if int(out.get("slam_state") or 0) == 0:
            # 站点表同步预热（毫秒级），整张栅格的本地副本丢后台：以前同步写
            # occupancy（几十万格 + sha）实测 4~5 秒，全挂在保存这个请求上，
            # 工作台就"点保存半天不回"。
            try:
                table = self._call(self._station_table)
                mid = str(table.get("map_id") or "")
                self._persist_local_map(mid, table.get("stations") or [], pull_occupancy=False)
                with self._lock:
                    self._table["at"] = 0.0
                    self._map_names["at"] = 0.0
                threading.Thread(target=self._persist_occupancy_bg, args=(mid,), daemon=True).start()
            except Exception as exc:
                LOGGER.warning("refresh after mapping save failed: %s", exc)
        return out

    def _persist_occupancy_bg(self, map_id: str) -> None:
        """保存后后台把栅格副本落到 maps/<图号>.occupancy.json（只影响排查用副本）。"""
        try:
            cache = self._persist_local_map(str(map_id or ""), None, pull_occupancy=True)
            LOGGER.info("occupancy persisted after mapping save: %s", cache.get("occupancy_file"))
        except Exception as exc:
            LOGGER.warning("occupancy persist after mapping save failed: %s", exc)

    def _invalidate_map_caches(self) -> None:
        with self._lock:
            self._table["at"] = 0.0
            self._map_names["at"] = 0.0
            self._snap["at"] = 0.0
            self._extras["at"] = 0.0
            self._rev["at"] = 0.0
        try:
            from navigation.agibot_runtime.map import points

            points.invalidate_grid_cache()
        except Exception:
            pass

    def _await_mapping_saved(self, out: Dict[str, Any]) -> Dict[str, Any]:
        from navigation.agibot_runtime.pose.frames import slam_state_now

        out = dict(out or {})
        if int(out.get("slam_state") or 0) == 0:
            return out
        deadline = time.time() + _MAPPING_SAVE_WAIT
        while time.time() < deadline:
            time.sleep(0.3)
            state_now = self._call_soft(slam_state_now, wait=1.0)
            if state_now == 0:
                out["slam_state"] = 0
                out.pop("warn", None)
                return out
        out["warn"] = "保存已下发，但 %.0f 秒内底盘没报建图结束；换图前先在平板上确认地图已保存" % _MAPPING_SAVE_WAIT
        return out

    def teleop(self, body: Dict[str, Any]) -> Dict[str, Any]:
        """工作台的遥控。op: enable / twist / stop / disable（和 8877 一样）。"""
        from navigation.agibot_runtime import api

        op = str(body.get("op") or "").strip().lower()
        if op in ("twist", "stop"):
            # 高频路径：独立锁。这条路只发速度，不碰任务账本。
            return self._call_teleop(lambda: api.teleop(op, body))
        return self._call(lambda: api.teleop(op, body))

    def set_nav_mode(self, precision: bool) -> Dict[str, Any]:
        from navigation.agibot_runtime import api

        return self._call(lambda: api.set_nav_mode(bool(precision)))

    def view_extras(self) -> Dict[str, Any]:
        """工作台要的读数（定位、限速、避障、点云、实时栅格元数据）。

        只做普通图，不带高精度那几块。**永远先把上一次的读数回出去，后台再刷新**：
        底盘没定上位/正在重定位时，`_fresh_odom`/`get_curr_pose` 单次会阻塞约 1 秒，
        一次 state_view 里要问好几遍，同步等就是 5~10 秒。工作台 1 秒轮询一次，
        等这一下就表现为"点云半天不出来、确认半天不响应"。
        """
        from navigation.agibot_runtime import api

        now = time.time()
        with self._lock:
            cached = dict(self._extras["value"] or {})
            age = now - self._extras["at"]
            busy = self._extras_busy
            if cached and not busy and age >= _EXTRAS_TTL and now >= self._extras_next:
                self._extras_busy = True
                start = True
            else:
                start = False
        if cached:
            if start:
                threading.Thread(target=self._refresh_extras, daemon=True).start()
            out = dict(cached)
            # 超过 3 秒没刷上才算旧：短暂滞后是刻意的（用旧值换响应速度），别让页面闪警告。
            out["stale"] = bool(age > 3.0)
            # 点云不跟这包缓存走。缓存要等 state_view，而 state_view 先问里程计，
            # 没定上位时问不到，补发就永远排不上，工作台看到的云两秒就没了。
            out["cloud"] = api.cloud_state(live=True)
            return out
        # 冷启动（还没有任何读数）：同步取一次，别的办法是让页面第一屏全是 null。
        value = self._call_soft(lambda: api.state_view(include_hd=False), wait=3.0)
        if not isinstance(value, dict) or not value:
            return {}
        with self._lock:
            self._extras.update(at=time.time(), value=value)
        value.setdefault("stale", False)
        value["cloud"] = api.cloud_state(live=True)
        return dict(value)

    def _refresh_extras(self) -> None:
        """后台刷新 view_extras 的缓存（单飞，失败了下次轮询再试）。"""
        from navigation.agibot_runtime import api

        started = time.time()
        try:
            value = self._call_soft(lambda: api.state_view(include_hd=False), wait=2.0)
            if isinstance(value, dict) and value:
                with self._lock:
                    self._extras.update(at=time.time(), value=value)
            spent = time.time() - started
            if spent > 1.0:
                # 底盘没定上位时 state_view 会到秒级，留一行痕好定位"页面又慢了"。
                LOGGER.warning("agibot view extras slow: %.1fs", spent)
        except Exception as exc:
            LOGGER.warning("agibot view extras refresh failed: %s", exc)
        finally:
            spent = time.time() - started
            with self._lock:
                self._extras_busy = False
                # 慢一次就别马上再刷：底盘没定上位时 state_view 要 1 秒，
                # 连续刷会把 GDK 主锁占满，把发车/到点判断挤出去。
                self._extras_next = time.time() + (2.0 if spent > 0.4 else 0.0)

    def live_png(self) -> Optional[bytes]:
        from navigation.agibot_runtime import api

        return self._call_soft(api.live_png)

    def navigation_logs(self, limit: int = 300) -> Dict[str, Any]:
        # 读的是日志文件，不碰 GDK，不用抢主锁。
        from navigation.agibot_runtime import api

        return api.read_logs(limit)

    def map_stations(self, map_name: str) -> Optional[Dict[str, Any]]:
        """指定图的站点（历史图也认）。智元的图主键是数字 id。

        走 soft 锁：GDK 主锁被保存/发车占着时，宁可这次少几个站点也别把
        `/maps/{id}` 拖到十几秒（工作台是拿它画底图的）。
        """
        from navigation.agibot_runtime.map import maps as maps_mod

        try:
            map_id = int(str(map_name).strip())
        except (TypeError, ValueError):
            return None
        return self._call_soft(lambda: maps_mod._map_points_view(map_id), wait=2.0)

    def chassis_status(self) -> Dict[str, Any]:
        view = self._view()
        return {
            "ready": bool(view.get("ready")),
            "map_name": str(view.get("map_id") or ""),
            "position": view.get("position"),
            "mode": view.get("mode"),
            "task": view.get("task"),
        }

    # ------------------------------------------------------------ 去点
    def goto(
        self,
        *,
        station_id: str,
        idempotency_key: str,
        timeout_sec: float,
    ) -> Dict[str, Any]:
        """阻塞到终态：到点 / 失败 / 超时 / 被 stop() 打断。

        nav_hmi 的 `_goto` 只保证「任务起来了」，所以这里要自己收敛终态。
        """
        del idempotency_key  # 幂等在 NavigationService 做完了，GDK 不认这把 key。
        deadline = time.monotonic() + max(float(timeout_sec or 0), 1.0)
        with self._goto_lock:
            self._cancel.clear()

            try:
                table = self._call(self._station_table)
            except Exception as exc:
                return {"terminal_state": "FAILED", "error_code": "NAVIGATION_UNAVAILABLE",
                        "message": f"读取站点表失败：{exc}"}
            point_id, name = self._resolve_station(station_id, table)
            if point_id is None:
                return _rejected("NAVIGATION_UNKNOWN_STATION",
                                 f"station_id={station_id} 不在当前图上（{name}）")
            mode = table.get("mode") or "normal"
            map_id = int(table.get("map_id") or 0) if mode == "normal" else 0

            blocked = self._preflight(mode)
            if blocked is not None:
                return blocked

            from navigation.agibot_runtime.motion import navigation as nav

            gen_before = self._call(lambda: int(self._runtime().state._arrive["gen"]))
            with self._lock:
                self._nav_state = "NAVIGATING"

            try:
                if mode == "precision":
                    self._call(lambda: nav._goto_hd(point_id))
                else:
                    self._call(lambda: nav._goto(map_id, point_id))
            except Exception as exc:
                # 被挡住时 `_goto` 会抛，但后台重发线程还在跑（人走开会自己继续），
                # 所以「抛异常」不等于终态，下面继续等。
                LOGGER.warning("agibot goto rejected: station=%s point=%s err=%s",
                               station_id, point_id, exc)
                reason = str(exc)
                if not self._retrying():
                    with self._lock:
                        self._nav_state = "IDLE"
                    return {
                        "terminal_state": "FAILED",
                        "error_code": self._classify(reason),
                        "message": reason,
                        "evidence": {"arrived": False, "station_id": str(station_id)},
                    }

            if mode == "precision":
                return self._finish_precision(point_id, name, station_id, deadline)

            return self._wait_normal(point_id, name, station_id, gen_before, deadline)

    def _preflight(self, mode: str) -> Optional[Dict[str, Any]]:
        """和 nav_hmi 的 api_v1 一样的发车前预检：定位、漂移、车在墙上。"""
        from navigation.agibot_runtime.motion import navigation as nav
        from navigation.agibot_runtime.pose import frames, hdslam

        try:
            if mode == "precision":
                raw = dict(self._runtime().state._hd_pose)
                fresh = bool(raw.get("ok")) and time.time() - float(raw.get("at") or 0) <= 3.0
                if not (fresh and hdslam.hd_localized()):
                    return _rejected("NAVIGATION_NOT_READY",
                                     "高精度没有定位（先在网页上完成重定位）")
            else:
                loc = self._call(frames._loc)
                if not loc.get("ok") or int(loc.get("confidence") or 0) <= 0:
                    return _rejected("NAVIGATION_NOT_READY", "还没有定位，先在网页上对好位置再重定位")
            # 原地漂移和「车落在墙上」这两条 nav_hmi 在 _goto 里也会拦，这里提前给稳定的
            # error_code，免得把中文原因漏到上游。
            if mode == "normal":
                table = self._call(self._station_table)
                map_id = int(table.get("map_id") or 0)
                from navigation.agibot_runtime.map.points import _free_score

                rx, ry, _live = self._call(lambda: nav._robot_xy())
                if rx is not None and _free_score(map_id, rx, ry) == 0:
                    return _rejected("NAVIGATION_NOT_READY",
                                     "定位和地图对不上（车在地图里落到了墙上），先重定位")
        except Exception as exc:
            return {"terminal_state": "FAILED", "error_code": "NAVIGATION_UNAVAILABLE",
                    "message": f"发车前检查失败：{exc}"}
        return None

    def _retrying(self) -> bool:
        try:
            st = self._runtime().state
            return bool(st._retry["gen"]) and not bool(st._retry.get("done", True))
        except Exception:
            return False

    def _arrive_result(self, gen_before: int) -> Optional[Dict[str, Any]]:
        from navigation.agibot_runtime.motion import navigation as nav

        try:
            result = nav.arrive_state().get("result")
        except Exception:
            return None
        if not isinstance(result, dict):
            return None
        if int(result.get("gen") or -1) <= int(gen_before):
            return None
        return result

    def _task(self) -> Dict[str, Any]:
        from navigation.agibot_runtime.pose import frames

        try:
            return self._call(frames._task) or {}
        except Exception:
            return {}

    def _wait_normal(self, point_id: int, name: str, station_id: str,
                     gen_before: int, deadline: float) -> Dict[str, Any]:
        """普通模式收敛终态：到点监控结果 → 任务状态 → 超时。"""
        from navigation.agibot_runtime.motion import navigation as nav

        saw_task = False
        while True:
            if self._cancel.is_set():
                with self._lock:
                    self._nav_state = "IDLE"
                return {"terminal_state": "CANCELLED", "message": "上游停车",
                        "evidence": {"arrived": False, "station_id": station_id}}

            try:
                watching = bool(nav.arrive_state().get("watching"))
            except Exception:
                watching = False
            task = self._task()
            pstate = int(task.get("state") or 0)
            if int(task.get("type") or 0) == 1 and pstate in _RUNNING_TASK_STATES:
                saw_task = True
            if pstate in _RUNNING_TASK_STATES or watching:
                saw_task = saw_task or watching

            result = self._arrive_result(gen_before)
            if result is not None:
                ok = bool(result.get("ok"))
                with self._lock:
                    self._nav_state = "IDLE"
                return {
                    "terminal_state": "SUCCEEDED" if ok else "FAILED",
                    "error_code": "" if ok else "NAVIGATION_UNAVAILABLE",
                    "message": str(result.get("reason") or ""),
                    "evidence": {
                        "arrived": ok,
                        "station_id": station_id,
                        "point_id": point_id,
                        "name": name,
                        "dist_m": result.get("dist_m"),
                        "yaw_err_rad": result.get("yaw_err_rad"),
                    },
                }

            # 任务失败（8）且没有到点监控、也没有后台重发 → 真的完了。
            msg = str(task.get("message") or "")
            if pstate == 8 and saw_task and not watching and not self._retrying():
                with self._lock:
                    self._nav_state = "IDLE"
                return {
                    "terminal_state": "FAILED",
                    "error_code": "NAVIGATION_UNAVAILABLE",
                    "message": msg[:300] or "导航结束 state=8",
                    "evidence": {"arrived": False, "station_id": station_id},
                }
            if pstate == 7 and saw_task and not watching and not self._retrying():
                # 好结果但没等到结构化到点结果：再给到点监控 3s 收尾。
                settle = time.monotonic() + 3.0
                while time.monotonic() < settle:
                    result = self._arrive_result(gen_before)
                    if result is not None:
                        break
                    time.sleep(0.2)
                if result is not None:
                    continue
                with self._lock:
                    self._nav_state = "IDLE"
                return {
                    "terminal_state": "SUCCEEDED" if pstate == 7 else "FAILED",
                    "message": msg[:300] or "导航任务完成",
                    "evidence": {"arrived": True, "station_id": station_id,
                                 "point_id": point_id, "name": name, "verified": False},
                }

            if time.monotonic() >= deadline:
                with self._lock:
                    self._nav_state = "IDLE"
                return {
                    "terminal_state": "TIMED_OUT",
                    "error_code": "NAVIGATION_TIMED_OUT",
                    "message": "超过 timeout_sec 没到点",
                    "evidence": {"arrived": False, "station_id": station_id},
                }
            time.sleep(0.2)

    def _finish_precision(self, point_id: int, name: str, station_id: str,
                          deadline: float) -> Dict[str, Any]:
        """高精度：`_goto_hd` 已经阻塞到任务结束，用 tagloc 位姿量实际距离。"""
        from navigation.agibot_runtime.base import state as st
        from navigation.agibot_runtime.motion import navigation as nav

        try:
            gp = self._call(lambda: nav._hd_point_pose(point_id))
        except Exception:
            gp = None
        dist = None
        if gp is not None:
            wait_until = min(deadline, time.monotonic() + 5.0)
            while True:
                raw = dict(st._hd_pose)
                if raw.get("ok") and time.time() - float(raw.get("at") or 0.0) <= 3.0:
                    dist = math.hypot(float(gp["x"]) - float(raw["x"]),
                                      float(gp["y"]) - float(raw["y"]))
                    break
                if time.monotonic() >= wait_until:
                    break
                if self._cancel.is_set():
                    break
                time.sleep(0.3)
        with self._lock:
            self._nav_state = "IDLE"
        if self._cancel.is_set():
            return {"terminal_state": "CANCELLED", "message": "上游停车",
                    "evidence": {"arrived": False, "station_id": station_id}}
        if dist is None:
            # 厂家已经回任务完成，只是我们量不到距离：报 FAILED 就是假警报。
            return {
                "terminal_state": "SUCCEEDED",
                "message": "高精度到位（位姿暂时读不到，距离未校验）",
                "evidence": {"arrived": True, "station_id": station_id,
                             "point_id": point_id, "name": name, "dist_m": None},
            }
        from navigation.agibot_runtime import config as agi_cfg

        # 高精度没有我们的末端微调，到点精度就是厂家那个 5cm。
        tol = float(agi_cfg.HD_ARRIVE_XY)
        ok = dist <= tol
        return {
            "terminal_state": "SUCCEEDED" if ok else "FAILED",
            "error_code": "" if ok else "NAVIGATION_UNAVAILABLE",
            "message": "高精度到位" if ok else "高精度停得离点位太远（%.0fcm）" % (dist * 100),
            "evidence": {"arrived": ok, "station_id": station_id, "point_id": point_id,
                         "name": name, "dist_m": round(dist, 4)},
        }

    @staticmethod
    def _classify(message: str) -> str:
        text = str(message or "")
        if any(k in text for k in ("定位", "位姿", "漂", "墙上")):
            return "NAVIGATION_NOT_READY"
        if "手动" in text:
            return "RESOURCE_BUSY"
        if "没有这个点" in text or "没有站点" in text:
            return "NAVIGATION_UNKNOWN_STATION"
        if "地图" in text:
            return "NAVIGATION_UNKNOWN_MAP"
        return "NAVIGATION_UNAVAILABLE"

    # ------------------------------------------------------------ 停车
    def stop(self) -> Dict[str, Any]:
        self._cancel.set()
        from navigation.agibot_runtime.motion import chassis

        try:
            self._call(chassis._nav_stop)
        except Exception as exc:
            LOGGER.warning("agibot stop failed: %s", exc)
            return {"accepted": False, "error_code": "NAVIGATION_UNAVAILABLE",
                    "message": str(exc)}
        with self._lock:
            self._nav_state = "IDLE"
        return {"accepted": True, "terminal_state": "CANCELLED", "message": "已停车"}

    # ------------------------------------------------------------ 地图
    def load_map(self, map_id: str) -> Dict[str, Any]:
        """「载入」智元图 = 切过去。导航服务只在统一图库里找不到时才调这里。

        这里只切图、不重定位：nav 给的 map_id 没有位姿，硬按 0,0,0 定位会把车
        定到地图外面；定位留给页面/`switch_map`（它带位姿）。
        """
        from navigation.agibot_runtime.map import maps as maps_mod

        try:
            target = int(str(map_id).strip())
        except (TypeError, ValueError):
            return {"accepted": False, "error_code": "NAVIGATION_UNKNOWN_MAP",
                    "message": f"map_id={map_id} 不是智元地图编号"}
        try:
            self._call(lambda: maps_mod._switch(target))
        except Exception as exc:
            return {"accepted": False, "error_code": "NAVIGATION_UNKNOWN_MAP", "message": str(exc)}
        with self._lock:
            self._rev["at"] = 0.0
            self._snap["at"] = 0.0
            self._table["at"] = 0.0
        try:
            table = self._call(self._station_table)
            self._persist_local_map(str(target), table.get("stations") or [], pull_occupancy=True)
        except Exception as exc:
            LOGGER.warning("agibot load_map cache skipped: %s", exc)
        return {"accepted": True, "map_id": str(target)}

    def switch_map(self, map_name: str, x: float, y: float, yaw: float,
                   *, force_pose: bool = False) -> Dict[str, Any]:
        """切图。智元切图后会丢定位，所以这里顺手用给定位姿做一次重定位再等它恢复。

        `force_pose=True` 表示切之前定位已经掉了（nav 的语义）：照样用这份位姿
        重定位，因为全局定位不需要当前位姿。
        """
        del force_pose   # 智元全局重定位不依赖当前位姿，两种情形走同一条路
        from navigation.agibot_runtime.map import maps as maps_mod
        from navigation.agibot_runtime.pose import localize

        try:
            target = int(str(map_name).strip())
        except (TypeError, ValueError):
            return {"accepted": False, "error_code": "NAVIGATION_UNKNOWN_MAP",
                    "message": f"map_id={map_name} 不是智元地图编号"}
        try:
            self._call(lambda: maps_mod._switch(target))
        except Exception as exc:
            return {"accepted": False, "error_code": "NAVIGATION_VENDOR", "message": str(exc)}
        with self._lock:
            self._rev["at"] = 0.0
            self._snap["at"] = 0.0
            self._table["at"] = 0.0
        # 切完立刻按给定位姿重定位：不重定位的话 `ready` 永远是 False，
        # nav 的 switch_map 会判「定位没恢复」再把图切回去。
        try:
            self._call(lambda: localize._relocalize(float(x), float(y), float(yaw), True, target))
        except Exception as exc:
            LOGGER.warning("agibot relocalize after switch failed: %s", exc)
            return {"accepted": True, "map_id": str(target),
                    "message": f"已切图，但重定位没发出去：{exc}"}
        self._wait_localized()
        try:
            table = self._call(self._station_table)
            self._persist_local_map(str(target), table.get("stations") or [], pull_occupancy=True)
        except Exception as exc:
            LOGGER.warning("agibot switch_map cache skipped: %s", exc)
        return {"accepted": True, "map_id": str(target)}

    def _wait_localized(self, timeout: float = 12.0) -> bool:
        from navigation.agibot_runtime.pose import frames

        deadline = time.monotonic() + timeout
        while True:
            try:
                loc = self._call_soft(frames._loc, wait=0.5)
            except Exception as exc:
                LOGGER.debug("agibot localization probe failed: %s", exc)
                loc = None
            if isinstance(loc, dict) and loc.get("ok") and int(loc.get("confidence") or 0) > 0:
                return True
            if time.monotonic() >= deadline:
                return False
            time.sleep(0.25)

    def save_map(self, map_name: str, stations: List[Dict[str, Any]]) -> Dict[str, Any]:
        """改当前图已有站点的坐标，写回底盘 GDK 地图库（= 智元的「保存地图」）。

        只改已有站点的位姿，不增不删、不切图、栅格不动。落地方式：
        智元点位本来就在底盘库里，整表 `UpdateMapInfo` 写回即可，没有 FMS 包。
        """
        from navigation.agibot_runtime.map import points as points_mod

        try:
            table = self._call(self._station_table)
        except Exception as exc:
            return _rejected("NAVIGATION_VENDOR", str(exc))
        if str(table.get("map_id") or "") != str(map_name):
            return _rejected("NAVIGATION_UNKNOWN_MAP", "map_id is not the current map")
        if table.get("mode") == "precision":
            return _rejected("NAVIGATION_UNAVAILABLE",
                             "高精度点位请在网页上改；nav 只写普通地图的引导点")
        known = {str(row.get("station_id")): row for row in (table.get("stations") or [])}
        rows: List[Dict[str, Any]] = []
        for item in stations or []:
            station_id = str(item.get("station_id") or "").strip()
            hit = known.get(station_id)
            if hit is None:
                return _rejected("NAVIGATION_INVALID_REQUEST",
                                 f"station {station_id} is not on map {map_name}")
            rows.append(
                {
                    "id": int(hit["vendor_id"]),
                    "x": float(item.get("x") or 0.0),
                    "y": float(item.get("y") or 0.0),
                    "yaw": float(item.get("yaw") or 0.0),
                }
            )
        if not rows:
            return _rejected("NAVIGATION_INVALID_REQUEST", "stations is empty")
        try:
            out = self._call(lambda: points_mod._update_point_poses(int(map_name), rows))
        except Exception as exc:
            return _rejected("NAVIGATION_VENDOR", str(exc))
        # 写完让站点表缓存失效，下一次 /state 立刻是新坐标。
        with self._lock:
            self._snap["at"] = 0.0
            self._table["at"] = 0.0
        try:
            table = self._call(self._station_table)
            self._persist_local_map(str(map_name), table.get("stations") or [], pull_occupancy=False)
        except Exception as exc:
            LOGGER.warning("agibot save_map cache skipped: %s", exc)
        return {"accepted": True, "map_id": str(map_name), "updated": out.get("updated") or []}

    def delete_map(self, map_name: str) -> Dict[str, Any]:
        from navigation.agibot_runtime.map import maps as maps_mod

        try:
            target = int(str(map_name).strip())
        except (TypeError, ValueError):
            return {"accepted": False, "error_code": "NAVIGATION_UNKNOWN_MAP",
                    "message": f"map_id={map_name} 不是智元地图编号"}
        try:
            self._call(lambda: maps_mod._remove_map(target))
        except Exception as exc:
            return {"accepted": False, "error_code": "NAVIGATION_VENDOR", "message": str(exc)}
        with self._lock:
            self._map_names["at"] = 0.0
        return {"accepted": True, "map_id": str(target)}

    def draw_map(self, action: str, map_name: str = "") -> Dict[str, Any]:
        """建图启停。action: start / finish / cancel（和 nav 的 /maps/drawing/* 对齐）。"""
        del map_name   # 智元建图图名由底盘自己分配，起始时不接受外部名字
        from navigation.agibot_runtime.map import mapping

        # 底层认 start/save/cancel（见 map/mapping._mapping）。nav 的 /maps/drawing/finish
        # 对应底层的 save；以前直传 "finish" 会命中"未知建图操作"，会话停在采集中。
        op = {"start": "start", "finish": "save", "cancel": "cancel"}.get(str(action or "").lower())
        if op is None:
            return {"accepted": False, "error_code": "NAVIGATION_INVALID_REQUEST",
                    "message": f"unknown drawing action: {action}"}
        try:
            out = self._call(lambda: mapping._mapping(op))
        except Exception as exc:
            return {"accepted": False, "error_code": "NAVIGATION_VENDOR", "message": str(exc)}
        # 不在这里等 slam_state 归 0：nav 的 _wait_new_map 已经在等底盘把新图报出来，
        # 这里再等一遍等于同一个 20 秒等两次。
        return {"accepted": True, "result": out}

    def clear_mapping(self) -> None:
        try:
            self._call(lambda: self._runtime().state._slam.cancel_mapping())
        except Exception as exc:
            LOGGER.debug("agibot clear_mapping skipped: %s", exc)

    # ------------------------------------------------------------ 手动 / 急停 / 限速
    def manual_speed(self, *, enabled: bool, vx_m: float, vy_m: float, w_rad: float) -> Dict[str, Any]:
        """平台 /maps/manual。enabled=False 就是停车。"""
        from navigation.agibot_runtime.motion import chassis

        try:
            if not enabled:
                self._call(lambda: chassis.teleop("disable", {}))
                return {"accepted": True}
            out = self._call(lambda: chassis.teleop("enable", {}))
            self._call(lambda: chassis.teleop("twist", {"vx": vx_m, "vy": vy_m, "wz": w_rad}))
        except Exception as exc:
            return {"accepted": False, "error_code": "NAVIGATION_UNAVAILABLE", "message": str(exc)}
        return {"accepted": True, "enabled": bool(out.get("enabled"))}

    def emergency_stop(self, *, engaged: bool) -> Dict[str, Any]:
        """软件急停。智元没有对应的 GDK 接口，用遥控停车 + 取消任务代替。

        车上按钮的硬件急停不走这里。
        """
        from navigation.agibot_runtime.motion import chassis

        try:
            if engaged:
                self._call(chassis._nav_stop)
                self._call(lambda: chassis.teleop("stop", {}))
            else:
                self._call(lambda: chassis.teleop("disable", {}))
        except Exception as exc:
            return {"accepted": False, "error_code": "NAVIGATION_UNAVAILABLE", "message": str(exc)}
        return {"accepted": True, "engaged": bool(engaged)}

    def tune(self, body: Dict[str, Any]) -> Dict[str, Any]:
        """写入速度或避障参数，立刻返回 operation_id。重启进度落在 runtime/tune_ops.json。"""
        from navigation import agibot_tune

        kind = str(body.get("kind") or "").strip()
        if kind not in ("speed", "avoid_3d", "inflation"):
            return _rejected("NAVIGATION_INVALID_REQUEST", "kind must be speed, avoid_3d, or inflation")
        try:
            request = self._tune_request(kind, body)
        except (TypeError, ValueError) as exc:
            return _rejected("NAVIGATION_INVALID_REQUEST", str(exc))
        op = agibot_tune.new_op(kind, request)
        path = agibot_tune.ops_path()
        agibot_tune.put_op(path, op)
        try:
            written = self._call(lambda: self._tune_write(kind, request))
        except Exception as exc:
            failed = agibot_tune.fold(op, {"busy": False, "result": {"ok": False, "error": str(exc)}}, None)
            failed["stage"] = "写入失败"
            agibot_tune.put_op(path, failed)
            return _rejected("NAVIGATION_UNAVAILABLE", str(exc))
        restart = written.get("restart") if isinstance(written, dict) else None
        needs = isinstance(restart, dict) and bool(
            restart.get("started") or restart.get("queued") or restart.get("background"))
        if needs:
            op["state"] = "RESTARTING"
            op["stage"] = "准备重启导航"
            agibot_tune.put_op(path, op)
            threading.Thread(
                target=self._watch_tune, args=(op["operation_id"],), name="tune-%s" % op["operation_id"],
                daemon=True,
            ).start()
        else:
            warn = ""
            if isinstance(written, dict):
                warn = str(written.get("warn") or written.get("warning") or "")
            applied = self._tune_applied()
            if warn:
                done = agibot_tune.fold(op, {"busy": False, "result": {"ok": False, "error": warn}}, applied)
            else:
                done = agibot_tune.fold(op, {"busy": False, "finished": time.time(), "result": {"ok": True, "skipped": True}}, applied)
                if warn:
                    done["message"] = warn
            agibot_tune.put_op(path, done)
            op = done
        return {"accepted": True, "operation_id": op["operation_id"], "state": op["state"]}

    def tune_status(self, operation_id: str) -> Optional[Dict[str, Any]]:
        from navigation import agibot_tune

        op = agibot_tune.get_op(agibot_tune.ops_path(), operation_id)
        if op is None:
            return None
        if op.get("state") == "RESTARTING":
            op = self._sync_tune(op)
        return op

    def _tune_request(self, kind: str, body: Dict[str, Any]) -> Dict[str, Any]:
        if kind == "speed":
            if body.get("vx") is not None:
                return {"vx": float(body["vx"])}
            if body.get("speed_level") is not None:
                level = int(body["speed_level"])
                if level < 1 or level > 100:
                    raise ValueError("speed_level must be 1–100")
                from navigation.agibot_runtime import config as agi_cfg
                low = float(agi_cfg.NAV_SPEED_MIN)
                high = float(getattr(agi_cfg, "NAV_SPEED_MAX", agi_cfg.LIN_MAX))
                vx = low + (float(level) - 1.0) / 99.0 * max(high - low, 1e-6)
                return {"vx": vx, "speed_level": level}
            raise ValueError("speed requires vx or speed_level")
        if kind == "avoid_3d":
            if "on" not in body:
                raise ValueError("avoid_3d requires on")
            return {"on": bool(body.get("on"))}
        if body.get("factor") is None and body.get("radius") is None:
            raise ValueError("inflation requires factor or radius")
        request: Dict[str, Any] = {}
        if body.get("factor") is not None:
            request["factor"] = float(body["factor"])
        if body.get("radius") is not None:
            request["radius"] = float(body["radius"])
        return request

    def _tune_write(self, kind: str, request: Dict[str, Any]) -> Dict[str, Any]:
        if kind == "speed":
            from navigation.agibot_runtime.motion import tuning
            return tuning.set_nav_speed(request["vx"])
        from navigation.agibot_runtime.motion import avoid
        if kind == "avoid_3d":
            return avoid.set_3d(request["on"])
        return avoid.tune_inflation(request.get("factor"), request.get("radius"))

    def _tune_applied(self) -> Dict[str, Any]:
        from navigation.agibot_runtime.motion import avoid, tuning
        speed = tuning.nav_speed_status()
        three_d = avoid.status_3d()
        status = avoid.avoid_status(ttl=0)
        radii = [item.get("inflation") for item in (status.get("files") or []) if item.get("inflation") is not None]
        return {
            "vx": speed.get("vx"),
            "caps": speed.get("caps") or {},
            "enable_3d": three_d.get("enable_3d"),
            "inflation_radius": min(radii) if radii else None,
        }

    def _watch_tune(self, operation_id: str) -> None:
        from navigation import agibot_tune
        from navigation.agibot_runtime.motion.avoid import restart_state

        path = agibot_tune.ops_path()
        deadline = time.time() + 40.0
        while time.time() < deadline:
            op = agibot_tune.get_op(path, operation_id)
            if op is None or op.get("state") in ("SUCCEEDED", "FAILED"):
                return
            snap = restart_state()
            folded = agibot_tune.fold(op, snap, None)
            agibot_tune.put_op(path, folded)
            if not snap.get("busy") and (snap.get("result") is not None or snap.get("finished")):
                folded = agibot_tune.fold(op, snap, self._tune_applied())
                agibot_tune.put_op(path, folded)
                return
            time.sleep(0.4)
        op = agibot_tune.get_op(path, operation_id) or {}
        done = agibot_tune.fold(op, {"busy": False, "result": {"ok": False, "error": "重启超时"}}, self._tune_applied())
        agibot_tune.put_op(path, done)

    def _sync_tune(self, op: Dict[str, Any]) -> Dict[str, Any]:
        """本进程还在就读内存进度；execv 之后内存是空的，按已经写进文件的参数收口。"""
        from navigation import agibot_tune
        from navigation.agibot_runtime.motion.avoid import restart_state

        snap = restart_state()
        if snap.get("busy") or snap.get("result") is not None or snap.get("finished"):
            folded = agibot_tune.fold(op, snap, self._tune_applied() if not snap.get("busy") else None)
        else:
            folded = agibot_tune.fold(
                op, {"busy": False, "finished": time.time(), "result": {"ok": True}}, self._tune_applied(),
            )
            folded["stage"] = "重启后已重新连上"
        agibot_tune.put_op(agibot_tune.ops_path(), folded)
        return folded

    def set_speed_level(self, level: int) -> Dict[str, Any]:
        """nav 的 1~100 档 → 智元的米每秒。按 yaml 的上下限线性映射。"""
        from navigation.agibot_runtime import config as agi_cfg
        from navigation.agibot_runtime.motion import tuning

        low = float(agi_cfg.NAV_SPEED_MIN)
        high = float(getattr(agi_cfg, "NAV_SPEED_MAX", agi_cfg.LIN_MAX))
        span = max(high - low, 1e-6)
        vx = low + (float(level) - 1.0) / 99.0 * span
        try:
            out = self._call(lambda: tuning.set_nav_speed(vx))
        except Exception as exc:
            return {"accepted": False, "error_code": "NAVIGATION_UNAVAILABLE", "message": str(exc)}
        return {
            "accepted": True,
            "speed_level": int(level),
            "vx_mps": round(float(out.get("vx") or vx), 3),
            "message": out.get("warn") or "speed updated",
        }

    # ------------------------------------------------------------ 诊断
    def readiness_report(self) -> Dict[str, Any]:
        view = self._view()
        return {
            "mode": view.get("mode"),
            "ready": bool(view.get("ready")),
            "reason": view.get("not_ready") or "",
            "map_id": view.get("map_id"),
            "stations": len(view.get("stations") or []),
        }
