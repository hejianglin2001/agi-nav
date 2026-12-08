"""位姿：里程计订阅、curr_pose 可信度、建图期坐标换算。

这是全项目唯一的"坐标出口"：网页拿到的 x/y/yaw 一定是地图系（或明确的
mapping/odom 帧），点位、底图、去点目标都跟它对齐。

三条实测定死的规则（都在这一层实现，别在上层再翻）：
  1. /slam/odom 发的是"里程计系在车体下的位姿"= 逆变换，换算必须取逆
     （geometry._odom_to_map）。直接当位姿用会让图标绕原点翻 180°，
     表现就是"建图时所有遥控操作全反"。
  2. curr_pose 是上一张图的残留时不能画 → `_curr_trusted` 看它是否跟着里程计动。
  3. 保存后 odom 会跳原点 → `_pose_from_bridge` 锚在保存点跟增量，图标不甩飞。
"""
import json
import math
import os
import threading
import time

from .. import config

from ..base import state
from ..base.geometry import _odom_to_map, _quat_yaw, _vec3, _wrap
from ..base.trace import _trace
from ..base.state import (
    _cal,
    _cal_try,
    _curr_cache,
    _curr_live,
    _drive,
    _keep,
    _last_good,
    _live,
    _localized_once,
    _loc_hold,
    _mark_cache,
    _mapping_sign,
    _map_origin,
    _odom_bridge,
    _drift,
    _slam_cache,
    _task_cache,
    _live_lock,
)

# GDK 调用要拿主锁。由 runtime 注入真实实现（避免帧模块反向依赖初始化模块）。
_executor = None
# 普通模式续定位基线的写盘节流（本模块内部用，没必要进 state）
_map_pose_mark = {"at": 0.0}
# get_odom_info 拉取节流（话题停更时的兜底，别高于 20Hz）
_pull_gate = {"at": 0.0, "fail_at": 0.0, "err": ""}
# 取不到里程计时的退避：GDK 内部会等下一帧再报 "Slam odom is null"，单次约 1 秒。
# 控制台一次刷新会并行打状态、目录、底图，它们在主锁上排队。0.5 秒挡不住：
# 排头那次花掉 1 秒，后面的请求一看退避过期又各等 1 秒，整页就到 5 秒。
_ODOM_FAIL_BACKOFF = 2.0
# get_curr_pose 读失败后的短退避（重定位过程中同样会阻塞，别每个 view 都再啃一遍）
_curr_fail = {"at": 0.0}


def _set_executor(fn):
    global _executor
    _executor = fn


# ---------------------------------------------------------------- 标定（已废弃）
# odom 和地图系之间是固定的逆变换（见 geometry._odom_to_map），没有什么可"学"的。
# 以前那套"旋转+平移"标定只在学它的那个点上成立，车一离开就漂（实测 0.5m 外偏 30cm），
# 正是图标乱晃、建图方向全反、保存后跳一下、点位和导航带偏的总根源。
# 这里保留同名函数，只是因为点位兼容和前端文案还引用它；换算本身走 _odom_to_map。
def _load_cal():
    _cal.update(ok=True, rot=0.0, tx=0.0, ty=0.0, at=time.time(), src="invert")


def _clear_cal(src="reset"):
    _cal.update(ok=True, rot=0.0, tx=0.0, ty=0.0, at=time.time(), src="invert")
    _trace("cal n/a src=%s (odom→map 固定逆变换，不需要标定)" % src)


def _persist_cal():
    pass


def _apply_cal(x, y, yaw=None):
    """里程计 → 地图系。纯取逆，不看 _cal。"""
    mx, my, myaw = _odom_to_map(float(x), float(y), 0.0 if yaw is None else float(yaw))
    return (mx, my, myaw) if yaw is not None else (mx, my)


def _map_from_odom(sample):
    """odom 采样 → 地图系 (x, y, yaw)。"""
    x, y, yaw = _apply_cal(sample["x"], sample["y"], sample.get("yaw") or 0.0)
    return float(x), float(y), float(yaw)


def _learn_cal(reason="reloc"):
    """只做自检：真值必须和 odom 逆变换对得上；对不上说明两者不同源，记一笔。

    不再"学"任何东西 —— 换算关系是固定的（geometry._odom_to_map）。在主锁里调用。
    """
    if state._mapping_active or _keep["on"]:
        return False
    sample = _fresh_odom(0.5)
    if not sample:
        _trace("cal check skip no_odom reason=%s" % reason)
        return False
    try:
        curr = state._slam.get_curr_pose()
        cx, cy = float(curr.position.x), float(curr.position.y)
        cyaw = _quat_yaw(curr.orientation)
    except Exception as exc:
        _trace("cal check skip no_curr reason=%s err=%s" % (reason, exc))
        return False
    mx, my, myaw = _map_from_odom(sample)
    err = math.hypot(mx - cx, my - cy)
    dyaw = abs(_wrap(myaw - cyaw))
    _trace("cal check src=%s err=%.3fm dyaw=%.1fdeg curr=%.3f,%.3f,%.3f odom=%.3f,%.3f,%.3f"
           % (reason, err, math.degrees(dyaw), cx, cy, cyaw,
              float(sample["x"]), float(sample["y"]), float(sample.get("yaw") or 0.0)))
    return err < 0.15 and dyaw < math.radians(10)


def _schedule_cal(reason="auto", delay=0.0, min_gap=3.0):
    """已经不需要学标定了，保留空壳让老调用点不炸。"""
    return False


def pose_cal():
    """兼容老接口：现在没有可调的标定，只报告 odom↔map 用的是固定逆变换。"""
    return {
        "ok": True,
        "mode": "invert",
        "rot": 0.0,
        "rot_deg": 0.0,
        "tx": 0.0,
        "ty": 0.0,
        "at": time.time(),
        "src": "invert",
    }


def set_pose_cal(action):
    action = str(action or "check")
    if action == "check":
        _learn_cal("manual")
    _trace("cal ignored action=%s (odom→map 固定逆变换，无需标定)" % action)
    return pose_cal()


# ---------------------------------------------------------------- 遥控推算（没有里程计时兜底）
def _persist_origin():
    try:
        with open(config.ORIGIN_FILE, "w") as handle:
            json.dump({"on": bool(_map_origin["on"]), "x": float(_map_origin["x"]), "y": float(_map_origin["y"])}, handle)
    except OSError:
        pass


def _load_origin():
    try:
        data = json.load(open(config.ORIGIN_FILE))
    except (OSError, ValueError, TypeError):
        return
    if not data.get("on"):
        return
    _map_origin["on"] = True
    _map_origin["x"] = float(data.get("x") or 0.0)
    _map_origin["y"] = float(data.get("y") or 0.0)


def _persist_save_mark():
    try:
        with open(config.SAVE_MARK_FILE, "w") as handle:
            json.dump(state._save_mark, handle)
    except OSError:
        pass


def _load_save_mark():
    try:
        data = json.load(open(config.SAVE_MARK_FILE))
    except (OSError, ValueError, TypeError):
        return
    if not (data and data.get("ok")):
        return
    if data.get("frame") == "map":
        x, y = float(data["x"]), float(data["y"])
        yaw = float(data.get("yaw") or 0.0)
    elif data.get("frame") == "odom":
        # 老文件存的是里程计系（逆变换前的值），按固定逆变换迁到地图系。
        mx, my, myaw = _odom_to_map(float(data["x"]), float(data["y"]), float(data.get("yaw") or 0.0))
        x, y, yaw = mx, my, myaw
        _trace("save_mark migrate odom->map (%.3f,%.3f,%.3f)" % (x, y, yaw))
    elif data.get("odom_x") is not None:
        mx, my, myaw = _odom_to_map(float(data["odom_x"]), float(data["odom_y"]),
                                    float(data.get("yaw") or 0.0))
        x, y, yaw = mx, my, myaw
        _trace("save_mark migrate legacy odom_x/y -> map (%.3f,%.3f,%.3f)" % (x, y, yaw))
    else:
        x, y = float(data["x"]), float(data["y"])
        yaw = float(data.get("yaw") or 0.0)
    state._save_mark = {
        "ok": True,
        "x": x,
        "y": y,
        "yaw": yaw,
        "frame": "map",
    }


def _mapping_now():
    return state._mapping_active


def _seed_drive(x=None, y=None, yaw=None):
    if x is None or y is None:
        held = _live.get("held")
        if not held:
            mark = _mapping_mark()
            if not mark.get("ok"):
                return False
            x, y = mark["x"], mark["y"]
            yaw = float(yaw if yaw is not None else 0.0)
        else:
            x = float(held["x"])
            y = float(held["y"])
            yaw = float(held.get("yaw") or 0.0) if yaw is None else float(yaw)
    _drive["x"] = float(x)
    _drive["y"] = float(y)
    _drive["yaw"] = float(yaw or 0.0)
    _drive["at"] = time.time()
    _drive["on"] = True
    return True


def _advance(vx, vy, wz):
    if _mapping_now() or not _keep["on"]:
        _drive["on"] = False
        return
    now = time.time()
    if not _drive["on"] and not _seed_drive():
        return
    dt = min(0.2, max(0.0, now - _drive["at"]))
    yaw = _drive["yaw"]
    c, s = math.cos(yaw), math.sin(yaw)
    # 画面右是 +X、上是 +Y，箭头朝航向。前进沿箭头。
    _drive["x"] += (c * vx + s * vy) * dt
    _drive["y"] += (-s * vx + c * vy) * dt
    _drive["yaw"] -= wz * dt
    _drive["at"] = now


# ---------------------------------------------------------------- 任务 / 定位状态
def _task():
    # 网页轮询时，GDK 异步结果偶发 Broken promise，缓存一下避免刷屏报错。
    now = time.time()
    if now - _task_cache["at"] < config.TASK_CACHE_TTL and _task_cache["value"]:
        return dict(_task_cache["value"])
    try:
        task = state._pnc.get_task_state()
        value = {
            "id": int(task.id),
            "state": int(task.state),
            "type": int(task.type),
            "message": str(task.message or ""),
        }
    except Exception as exc:
        msg = str(exc)
        # 这几种都是 GDK 异步接口的瞬时失败，下一帧就好了。
        # 直接抛出去会变成网页上一条红字（用户看到"GetTaskState failed"），没意义。
        if ("Broken promise" in msg or "future_error" in msg
                or "GetTaskState" in msg or "GetSlamState" in msg):
            _trace("task gdk soft-fail: %s" % msg, history=False)
            # 网页轮询这条路也必须能触发自愈：以前只有 chassis._task_state（跑任务时
            # 才走）会判"句柄死了"，于是空闲时导航一重启就永远卡在 stale，
            # 用户看到的就是"程序卡住了、不接新目标"。见 chassis.note_task。
            _note_task_failed(msg)
            # 必须带 stale="读失败，这是旧值"。到点监控靠 type/state 判断
            # "官方任务是不是结束了"，把一次读失败当成"任务结束"会导致
            # 还剩几十厘米就取消导航、改由底盘硬挪（实测 21:41:54 就是：
            # GetTaskState failed → 误判结束 → 在 0.33m 处取消）。
            stale = dict(_task_cache["value"])
            stale["stale"] = True
            return stale
        raise
    _task_cache["at"] = now
    _task_cache["value"] = value
    _note_task_ok()
    return dict(value)


def _note_task_failed(msg):
    """通知句柄健康监测（实现在 chassis 里，见 chassis.note_task）。

    局部 import：chassis 顶层 import 了本模块，反过来顶层 import 会成环。
    """
    try:
        from ..motion import chassis
        chassis.note_task(False, msg)
    except Exception:
        pass


def _note_task_ok():
    try:
        from ..motion import chassis
        chassis.note_task(True)
    except Exception:
        pass


def slam_state():
    now = time.time()
    if now - _slam_cache["at"] < config.SLAM_CACHE_TTL:
        return _slam_cache["value"]
    try:
        value = int(state._slam.get_slam_state())
    except Exception as exc:
        msg = str(exc)
        if "Broken promise" in msg or "future_error" in msg:
            _trace("slam gdk soft-fail: %s" % msg, history=False)
            return _slam_cache["value"]
        raise
    _slam_cache["at"] = now
    _slam_cache["value"] = value
    return value


def slam_state_now():
    """问一次底盘当前 slam 状态，**不吃 1 秒缓存**。

    建图保存要等 slam_state 归 0 才算写完盘，走缓存会读到"还在建图中"的旧值。
    失败回 None：调用方据此继续等，别把"读不到"当成"已经存好了"。
    """
    try:
        value = int(state._slam.get_slam_state())
    except Exception as exc:
        _trace("slam state now fail: %s" % str(exc), history=False)
        return None
    _slam_cache["at"] = time.time()
    _slam_cache["value"] = value
    return value


def _set_slam_cache(value):
    _slam_cache["at"] = time.time()
    _slam_cache["value"] = int(value)


# 取不到里程计时顺带看一眼底盘运动控制状态。只读，不抢控制权。
# 10s 节流：/state 是 1Hz 轮询，没必要每秒问一次 GDK。
_restrict_probe = {"at": 0.0, "value": {}}


def _chassis_restrict():
    """查底盘为什么不出里程计 / 为什么不出控制权：控制模式 + 电源状态 + 底盘报错。

    受限状态（平板运动限制 / 节能模式 / 充电）时底盘不会单独给个"limited"字段，
    真正有信息量的是 error_code/error_msg，原样透出去比我们猜有用。

    **补电源状态（2026-11-30 现场）**：车插着充电枪时运动状态就是 LIMITED，
    仲裁器直接回 `rejected by arbitrator: motion state LIMITED: please check
    power mode and user setting`，而这段时间 motion_control_status 的
    error_code/error_msg 全是空的 —— 只读它就只能给一句"可能是受限"。
    `get_chassis_power_state()` 里的 charge_plug_insert_state /
    battery_charging_status 才是当时唯一能说清楚原因的字段。
    """
    now = time.time()
    if _restrict_probe["at"] and now - _restrict_probe["at"] < 10.0:
        return dict(_restrict_probe["value"])
    out = {}
    try:
        st = state._robot.get_motion_control_status()
        out["control_mode"] = int(getattr(st, "control_mode", -1))
        code = int(getattr(st, "error_code", 0) or 0)
        msg = str(getattr(st, "error_msg", "") or "")
        if code:
            out["error_code"] = code
        if msg:
            out["error_msg"] = msg
    except Exception as exc:
        out["error"] = str(exc)
    # 电源/充电/急停：这是 LIMITED 最常见的来源，且不影响定位查询。
    try:
        power = state._robot.get_chassis_power_state()
        cells = list(getattr(power, "battery_states", []) or [])
        charging = any(int(getattr(c, "battery_charging_status", 0) or 0) == 1 for c in cells)
        soc = [float(getattr(c, "battery_soc", 0) or 0) for c in cells]
        out["charge_plug"] = bool(int(getattr(power, "charge_plug_insert_state", 0) or 0))
        out["charging"] = charging
        out["charge_current"] = round(float(getattr(power, "charge_plug_input_current", 0) or 0), 1)
        out["estop_pedal"] = bool(int(getattr(power, "emergency_stop_pedal_state", 0) or 0))
        if soc:
            out["soc"] = round(sum(soc) / len(soc), 1)
    except Exception:
        pass
    _restrict_probe.update(at=now, value=out)
    return dict(out)


def _odom_fail_hint(err: str, chassis: dict = None) -> str:
    """GDK 取不到里程计时给一句能照做的解释。

    `get_odom_info` 给的是**带定位状态的里程计**（返回值里有 loc_state/
    loc_confidence），不是轮速里程计。所以取不到几乎总是"没定上位"，
    而不是传感器或 DDS 坏了。原始错误是英文枚举，现场看了会往硬件上想。
    """
    raw = str(err or "")
    low = raw.lower()
    if not ("odom" in low):
        return ""
    base = "底盘还没定上位，定位里程计取不到（不是传感器/网络故障）。"
    msg = str((chassis or {}).get("error_msg") or "")
    if msg:
        return base + "底盘报：%s。处理掉再重定位一次" % msg
    return (base + "先确认底盘不在受限状态：平板上的运动限制、节能/功率模式、"
            "充电中都会拦住；解除后再重定位一次")


def _loc_fail(exc):
    out = {"ok": False, "error": str(exc)}
    chassis = _chassis_restrict()
    if chassis:
        out["chassis"] = chassis
    hint = _odom_fail_hint(str(exc), chassis)
    if hint:
        out["hint"] = hint
    return out


def _loc():
    sample = _fresh_odom()
    if sample:
        return {"ok": True, "state": sample["loc_state"], "confidence": sample["confidence"]}
    # _fresh_odom 刚问过一次并失败。GDK 这次要等约 1 秒才报错，
    # 这里再问一遍，一次 /navigation/view 就变成两秒，排队的目录和底图再各等一次。
    if time.time() - float(_pull_gate.get("fail_at") or 0.0) < _ODOM_FAIL_BACKOFF:
        return _loc_fail(str(_pull_gate.get("err") or "GetOdomInfo failed"))
    try:
        odom = state._slam.get_odom_info()
    except Exception as exc:
        _pull_gate["fail_at"] = time.time()
        _pull_gate["err"] = str(exc)
        return _loc_fail(exc)
    return {"ok": True, "state": int(odom.loc_state), "confidence": int(odom.loc_confidence)}


# ---------------------------------------------------------------- 里程计
def _on_odom(proto, _info):
    _ingest_odom(proto)


def _ingest_odom(proto):
    """把一帧 odom 写进 _live。话题订阅和 get_odom_info 拉取共用这一条路径。

    导航 1.2.26 起不再往 /slam/odom 发消息（quark_transform_node.yaml 里
    pb_odometry_topic 被注释掉了），所以下面 _fresh_odom 会改问 GDK 拉取。
    """
    try:
        position = proto.pose.pose.position
        # 航向用四元数。orientation_euler.z 和它反号，不能拿来画箭头。
        # 注意：这里必须保持原样，不要翻符号 —— 建图画面吃的是这套 odom 系，
        # 翻了建图方向立刻反（见 config 里"里程计坐标系"那段）。
        yaw = _quat_yaw(proto.pose.pose.orientation)
        body = _vec3(getattr(proto, "velocity_body", None))
        ang = _vec3(getattr(proto, "ang_vel", None))
    except Exception as exc:
        now = time.time()
        if now - _live.get("odom_err_log", 0) > 5.0:
            _live["odom_err_log"] = now
            print("odom: %s" % exc, flush=True)
        return None
    now = time.time()
    if now - _live.get("odom_log", 0) > 2.0:
        _live["odom_log"] = now
        # 里程计太密，只进 /tmp 实时痕，不进历史日志。
        _trace(
            "odom x=%.3f y=%.3f yaw=%.3f body=%.3f,%.3f conf=%s"
            % (position.x, position.y, yaw, body[0], body[1], int(proto.loc_confidence)),
            history=False,
        )
    sample = {
        "ok": True,
        "x": float(position.x),
        "y": float(position.y),
        "z": float(position.z),
        "yaw": yaw,
        "body_vx": body[0],
        "body_vy": body[1],
        "body_wz": ang[2],
        "loc_state": int(proto.loc_state),
        "confidence": int(proto.loc_confidence),
        "at": time.time(),
    }
    with _live_lock:
        _live["odom"] = sample
        previous = _live.get("held")
        jumped_home = (
            previous
            and abs(sample["x"]) < 0.2
            and abs(sample["y"]) < 0.2
            and (abs(previous["x"]) > 0.5 or abs(previous["y"]) > 0.5)
        )
        # 保存后等重定位成功再退出 keep；单靠 confidence 会在 odom 跳原点时把图标甩飞。
        if int(proto.loc_confidence) > 0 and not _keep["on"]:
            _drive["on"] = False
        if state._mapping_active and not _map_origin["on"]:
            _map_origin["on"] = True
            _map_origin["x"] = sample["x"]
            _map_origin["y"] = sample["y"]
            _persist_origin()
        if not jumped_home and (state._mapping_active or (not _keep["on"] and int(proto.loc_confidence) > 0)):
            held = dict(sample)
            held["source"] = "held"
            _live["held"] = held
    return sample


def _fresh_odom(max_age=None):
    """取最近一帧里程计。话题停更就主动问 GDK（1.2.26 起 /slam/odom 不再发布）。

    节流到 20Hz：前端 10Hz 拉 /api/state、到点检查也会调这里，不节流会把
    get_odom_info 打爆。

    max_age 默认 **0.25s，不是 5s**：话题确实已经停发了（只剩下面这条 pull 通路），
    所以"新鲜度容忍"就等于"实际更新周期"。以前默认 5.0 时实测 at 每 5 秒才变一次
    （2026-11-03 11:45 在机器人上核对），任何"两帧比位移"的逻辑（比如 goto 的
    『车没动』判定）都只能拿到同一帧，位移恒为 0 → 车刚起步就被判成原地打转。
    """
    if max_age is None:
        max_age = 0.25
    with _live_lock:
        sample = _live.get("odom")
    stale = not sample or time.time() - sample["at"] > float(max_age)
    if not stale:
        return sample
    # 话题已经停了：改用接口拉。true 表示这帧是新拉的，不用再看缓存。
    now = time.time()
    if now - _pull_gate.get("fail_at", 0.0) < _ODOM_FAIL_BACKOFF:
        # 刚失败过：别再阻塞一次 GDK，直接走下面的旧帧兜底。
        pulled = None
    elif now - _pull_gate["at"] >= 0.05:
        _pull_gate["at"] = now
        pulled = _pull_odom_info_sample()
        if pulled:
            _pull_gate["fail_at"] = 0.0
            return pulled
        _pull_gate["fail_at"] = time.time()
    else:
        pulled = None
    if pulled:
        return pulled
    with _live_lock:
        sample = _live.get("odom")
    # 拉不到就用 2s 内的旧帧兜底（比旧逻辑的 5s 更严，但不会让调用方突然拿到 None）。
    if not sample or time.time() - sample["at"] > 2.0:
        return None
    return sample


def _odom_pose(sample):
    pose = {key: sample[key] for key in ("ok", "x", "y", "z", "yaw", "body_vx", "body_vy", "body_wz") if key in sample}
    pose["source"] = "odom"
    pose["loc_state"] = sample.get("loc_state")
    pose["confidence"] = sample.get("confidence")
    return pose


def _reset_odom_bridge(pose=None, sample=None):
    _odom_bridge["on"] = False
    # 不清 last：odom 重新起原点时（重定位回包会调这里）要拿"上一次显示的位置"
    # 重新锚定，直接把 last 清掉会退回保存点，图标当场往回跳一段。
    if pose is None or sample is None:
        return
    mx, my, myaw = _map_from_odom(sample)
    _odom_bridge["on"] = True
    _odom_bridge["ox"] = mx
    _odom_bridge["oy"] = my
    _odom_bridge["oyaw"] = myaw
    _odom_bridge["px"] = float(pose["x"])
    _odom_bridge["py"] = float(pose["y"])
    _odom_bridge["pyaw"] = float(pose.get("yaw") or 0.0)
    _odom_bridge["last"] = (_odom_bridge["px"], _odom_bridge["py"], _odom_bridge["pyaw"])


def _pull_odom_info_sample():
    """订阅停更时的兜底：直接问 GDK 要一帧里程计。

    走的还是 _ingest_odom，和话题回调完全同一条路径（held/_map_origin 等副作用一致），
    否则建图原点和"最后好位置"只有话题在时才更新。
    """
    try:
        odom = state._slam.get_odom_info()
    except Exception as exc:
        _pull_gate["err"] = str(exc)
        return None
    _pull_gate["err"] = ""
    return _ingest_odom(odom)


# ---------------------------------------------------------------- curr_pose 可信度
# get_curr_pose 是地图系真值，显示优先用它。每次都问，不缓存——缓存会让图标慢半拍。
# 只在读失败时退回 1s 内最后一次好值，避免偶发异常闪一下。
def _curr_pose_cached():
    now = time.time()
    if now - _curr_fail["at"] < _ODOM_FAIL_BACKOFF:
        # 刚读过一次失败：重定位没收敛时这调用会阻塞约 1 秒。
        # 没有上次的好值也要直接返回，不能因为缓存是空的就再问一遍。
        if _curr_cache["pose"] and now - _curr_cache["at"] < config.CURR_CACHE_TTL:
            return _curr_cache["pose"]
        return None
    try:
        curr = state._slam.get_curr_pose()
        x = float(curr.position.x)
        y = float(curr.position.y)
        yaw = _quat_yaw(curr.orientation)
    except Exception:
        _curr_fail["at"] = now
        return _curr_cache["pose"] if now - _curr_cache["at"] < config.CURR_CACHE_TTL else None
    _curr_fail["at"] = 0.0
    if not (math.isfinite(x) and math.isfinite(y) and math.isfinite(yaw)):
        return None
    _curr_cache.update(at=now, pose={"x": x, "y": y, "yaw": yaw})
    return _curr_cache["pose"]


# get_curr_pose 是否可信：只看官方定位状态 + 1s 滞回。
# 以前是拿"curr 有没有跟上里程计"判断，可定位本来就有 100~300ms 滞后，车一动就判旧值，
# 图标立刻跳到 odom+标定那套坐标（差好几米、航向还是镜像的），下一帧再跳回来 ——
# 页面上看就是"一直晃、转向先反后正"。
def _loc_usable(confident):
    st = _loc_hold
    now = time.time()
    confident = bool(confident)
    if st["on"] is None:
        st["on"] = confident
        return confident
    if confident == st["on"]:
        st["since"] = 0.0
        return st["on"]
    if not st["since"]:
        st["since"] = now
        return st["on"]
    if now - st["since"] < config.LOC_SWITCH_HOLD:
        return st["on"]
    st["on"] = confident
    st["since"] = 0.0
    if confident:
        # 保存后重定位回包经常丢。置信度从无到有的这一下，用来退出里程计锚点。
        st["rose_at"] = now
    _trace("loc usable -> %s" % confident)
    return confident


def _reset_curr_live(keep_last_good=True):
    """清 curr 缓存。默认**不清** _last_good：

    以前重定位回包就把它一起清掉，紧接着置信度还是 0，_pose 就落到"里程计取逆"那套
    近似坐标上，图标顺着里程计一路飘出图外（实测 map 坐标飘到 -2.3, -7.0）。
    """
    _curr_live.update(on=False, stale_at=0.0)
    _loc_hold.update(on=None, since=0.0)
    if not keep_last_good:
        _last_good.update(at=0.0)


def _robot_xy(sample=None):
    """当前机器人在**地图系**的位置：优先 get_curr_pose，其次标定后的里程计。"""
    live = _curr_pose_cached()
    if live:
        return float(live["x"]), float(live["y"]), live
    if sample is None:
        sample = _fresh_odom()
    if sample:
        mx, my = _apply_cal(sample["x"], sample["y"])
        return float(mx), float(my), None
    return None, None, None


# ---------------------------------------------------------------- 建图期坐标
def _mapping_mark():
    """当前里程计换算出的地图系位姿（建图期/兜底显示用）。

    不再读 trajectories.txt：那个文件里的格号是相对它自己的原点格，和地图系的米制
    坐标差了近 1 米，当保存点/兜底显示都会让图标偏一块。
    """
    sample = _fresh_odom()
    if not sample:
        return {"ok": False, "error": "没有里程计"}
    mx, my, myaw = _map_from_odom(sample)
    return {"ok": True, "x": mx, "y": my, "yaw": myaw}


def _mapping_mark_cached(ttl=None):
    now = time.time()
    ttl = config.MARK_CACHE_TTL if ttl is None else float(ttl)
    if _mark_cache["value"] and now - _mark_cache["at"] < ttl:
        return _mark_cache["value"]
    value = _mapping_mark()
    _mark_cache.update(at=now, value=value)
    return value


def _grid_written():
    """这次建图的栅格是否已经落盘（stop_mapping 之后是异步写）。"""
    try:
        return os.path.getmtime(config.GRID_TRAJ) >= float(state._mapping_start) - 1.0
    except OSError:
        return False


def _wait_grid_written(seconds=1.5):
    deadline = time.time() + float(seconds)
    while time.time() < deadline:
        if _grid_written():
            return True
        time.sleep(0.05)
    return False


def _saved_mark(ox=None, oy=None, yaw=None):
    """保存瞬间的位姿（地图系）：直接拿里程计取逆。

    以前用 trajectories.txt 的一端当保存点，但那个文件里的格号是"相对栅格自己记的
    原点格"，和保存后地图系的米制坐标差了一整段（实测偏 +0.80,-0.24m）。
    于是保存点、重定位后的真值、图标位置三者对不上：图标在保存时跳一下，
    之后用它当锚点的点位也全偏。现在统一走 odom 逆变换，保存前后是同一个点。
    """
    if ox is None or oy is None:
        sample = _fresh_odom()
        if not sample:
            return None
        ox, oy = float(sample["x"]), float(sample["y"])
        yaw = float(sample.get("yaw") or 0.0) if yaw is None else yaw
    mx, my, myaw = _odom_to_map(float(ox), float(oy), 0.0 if yaw is None else float(yaw))
    return {"x": mx, "y": my, "yaw": myaw, "src": "odom-invert"}


def _mapped_odom(x, y, yaw=None):
    """建图期/保存期：里程计 → 栅格/地图同一套坐标（取逆，见 geometry._odom_to_map）。"""
    mx, my, myaw = _odom_to_map(float(x), float(y), 0.0 if yaw is None else float(yaw))
    return (mx, my, myaw) if yaw is not None else (mx, my)


def _mapping_pose(sample, _curr=None):
    """建图中显示哪个：返回 (tag, x, y, yaw)，已经换到栅格/地图同一套坐标。

    建图期的实时栅格（/mapping/grid_map）就是保存后的那张图，坐标是地图系；
    而 /slam/odom 发的是逆变换，直接画会正好绕原点翻 180° ——
    也就是"前进看着后退、左转看着右转、所有操作全反"。要取逆才是车的真实位置，
    这样建图结束时图标也不用跳（保存后 get_curr_pose 就在同一个点）。
    curr 建图期不能信：那是上一张图的定位，已经停在那儿不跟车走。
    """
    mx, my, myaw = _mapped_odom(sample["x"], sample["y"], sample.get("yaw") or 0.0)
    return ("odom", float(mx), float(my), float(myaw))


def _pose_from_bridge(sample):
    """保存后跟里程计增量：锚在保存点，增量一律在地图系里算。

    odom 和地图系只差一个逆变换，所以"先换算再作差"和"车体增量转过去"等价，
    而且不会因为 odom 掉原点把图标甩飞（跳变自动重锚）。
    """
    base = None
    if state._save_mark and state._save_mark.get("ok"):
        base = state._save_mark
    else:
        base = _live.get("held")
    if not base:
        return None
    if not _odom_bridge.get("on"):
        # 重新锚定在"上一次显示的位置"，不是保存点：保存后车可能已经被推/开走一段，
        # 回到保存点就是一次肉眼可见的倒退跳。
        last = _odom_bridge.get("last")
        if last:
            _reset_odom_bridge({"x": last[0], "y": last[1], "yaw": last[2]}, sample)
        else:
            _reset_odom_bridge(base, sample)
    mx, my, myaw = _map_from_odom(sample)
    # odom 突然掉回原点附近（停建图后重算）：保留当前位姿，按新原点续跟。
    if (
        math.hypot(mx, my) < 0.25
        and math.hypot(_odom_bridge["ox"], _odom_bridge["oy"]) > 0.45
        and math.hypot(mx - _odom_bridge["ox"], my - _odom_bridge["oy"]) > 0.45
    ):
        last = _odom_bridge.get("last") or (_odom_bridge["px"], _odom_bridge["py"], _odom_bridge["pyaw"])
        _odom_bridge["px"], _odom_bridge["py"], _odom_bridge["pyaw"] = last
        _odom_bridge["ox"], _odom_bridge["oy"], _odom_bridge["oyaw"] = mx, my, myaw
    x = _odom_bridge["px"] + (mx - _odom_bridge["ox"])
    y = _odom_bridge["py"] + (my - _odom_bridge["oy"])
    yaw = _wrap(_odom_bridge["pyaw"] + _wrap(myaw - _odom_bridge["oyaw"]))
    _odom_bridge["last"] = (x, y, yaw)
    # 同步遥控推算起点，切到手推时不跳。
    _drive["x"], _drive["y"], _drive["yaw"] = x, y, yaw
    _drive["at"] = time.time()
    _drive["on"] = True
    pose = _odom_pose(sample)
    pose["x"], pose["y"], pose["yaw"] = x, y, yaw
    pose["frame"] = "map"
    return pose


def _reloc_after_save():
    """保存之后有没有收到过一次成功的重定位回包。

    用它而不是"有没有 curr"：保存刚做完时 curr 还是上一张图的位姿、置信度也可能还是旧值，
    直接信就会把图标甩到旧图上。
    """
    try:
        mark_at = float((state._save_mark or {}).get("at") or 0.0)
    except (TypeError, ValueError):
        mark_at = 0.0
    try:
        reloc_at = float((state._reloc or {}).get("at") or 0.0)
    except (TypeError, ValueError):
        return False
    return int((state._reloc or {}).get("result") or 0) == 1 and reloc_at > mark_at


def _still(sample):
    """车是不是基本没动（只看车体速度，不看位置）。"""
    if not sample:
        return False
    return (
        abs(float(sample.get("body_vx") or 0.0)) < config.STILL_V
        and abs(float(sample.get("body_vy") or 0.0)) < config.STILL_V
        and abs(float(sample.get("body_wz") or 0.0)) < config.STILL_W
    )


def _drift_settled(curr, now):
    """跳变之后 curr 自己稳住了没有？稳住了就说明是定位收敛到新位置，不是持续漂。

    只比相邻两帧不够：_pose() 被前端 10Hz 和到点检查一起调，间隔长短不一。
    所以拿一个固定的基准点算绝对位移，谁调用、调多密都不影响判定。
    """
    base = _drift.get("settle_base")
    if base is None:
        _drift["settle_base"] = (float(curr["x"]), float(curr["y"]))
        _drift["settle_at"] = now
        return False
    moved = math.hypot(curr["x"] - base[0], curr["y"] - base[1])
    if moved > config.DRIFT_SETTLE_XY:
        # 还在动：重新以当前位置为基准计时
        _drift["settle_base"] = (float(curr["x"]), float(curr["y"]))
        _drift["settle_at"] = now
        return False
    return now - float(_drift["settle_at"] or now) >= config.DRIFT_SETTLE_SEC


def _drift_clear():
    _drift["settle_base"] = None
    _drift["settle_at"] = 0.0
    _drift["n"] = 0
    # 不清 log_at 的话，goto 的 10s 拒绝窗口还会继续把导航挡在外面。
    _drift["log_at"] = 0.0


def _drift_filter(curr, sample, now):
    """位姿在物理上不可能地跳 → 这是底盘定位在漂，不是车在动。返回 (位姿, 是否判定漂移)。

    实测两种漂法：
      1) 车静止、轮速 0，curr 从 (1.149,-0.136) 一路漂到 (-4.44,-1.90)，5.8m；
      2) 漂的时候 odom 的 body 速度也一起虚高（实测 -1.26,-1.13 m/s）——
         所以**不能**只用"车没动"来判断，否则高速漂移会被当成"车在跑"采纳，
         再把 _last_good 污染掉，定位掉了就冻在那个垃圾点上。
    所以再加一条物理上限：车限速 1.0 m/s，位移速率超过 1.6 m/s 一定是跳变。

    还必须留出口（见 _drift_settled）：车走完一段、定位才追上来时只是"跳一次然后稳住"，
    真漂移是"持续在变"。分不清就会把 _last_good 永久钉在旧位置：每帧都算同样的
    大跳变→判漂→不更新 _last_good→下一帧继续判漂，自我维持，goto 一直拒。
    """
    if not sample or not _last_good["at"]:
        return curr, False
    jump = math.hypot(curr["x"] - _last_good["x"], curr["y"] - _last_good["y"])
    dt = max(0.05, now - float(_last_good["at"]))
    too_fast = jump / dt > config.DRIFT_MAX_SPEED and jump > config.DRIFT_XY
    if _still(sample) and jump > config.DRIFT_XY:
        why = "still"
    elif too_fast:
        why = "%.1fm/s" % (jump / dt)
    else:
        _drift["settle_base"] = None
        return curr, False
    if _drift_settled(curr, now):
        # 定位已收敛：接受它，并把 drift 状态一并清掉（含 goto 的拒绝窗口）。
        # 必须在这里就把 _last_good 顶上，否则下一帧拿的还是旧基准，
        # 又会算一次同样的跳变 → 刚解除就重新判漂（实测就是这么来回抖的）。
        _trace("pose drift settled take curr=%.3f,%.3f frozen=%.3f,%.3f" % (
            curr["x"], curr["y"], _last_good["x"], _last_good["y"]))
        _drift_clear()
        _last_good.update(at=now, x=float(curr["x"]), y=float(curr["y"]),
                          yaw=float(curr.get("yaw") or 0.0))
        return curr, False
    if now - _drift["log_at"] > 3.0:
        _drift["log_at"] = now
        _drift["n"] += 1
        _trace("pose drift %s moved %.2fm curr=%.3f,%.3f frozen=%.3f,%.3f" % (
            why, jump, curr["x"], curr["y"], _last_good["x"], _last_good["y"]))
    return {"x": _last_good["x"], "y": _last_good["y"], "yaw": _last_good["yaw"]}, True


def _pose():
    sample = _fresh_odom()
    confident = bool(sample and int(sample.get("confidence") or 0) >= config.LOC_CONF_MIN)
    # 带滞回的可用性判断每帧都要喂一次，否则它内部计时器永远不推进。
    loc_ok = _loc_usable(confident)

    # 0) 建图中：实时栅格和里程计同一套，直接用里程计。
    if state._mapping_active and sample:
        tag, mx, my, myaw = _mapping_pose(sample)
        pose = _odom_pose(sample)
        pose["x"], pose["y"], pose["yaw"] = mx, my, myaw
        pose["source"] = "curr" if tag == "curr" else "odom"
        pose["frame"] = "mapping"
        return pose

    # 1) 刚保存、还没定上：锚在保存点跟增量。这时 curr 还是旧图的，绝不能用。
    if _keep["on"]:
        # 定上了就退出 keep（判据是"保存之后的重定位回包 + 有置信度 + curr 拿得到"，
        # 不是回包本身：回包时 curr 往往还没收敛）。
        # 以前这条退出写在 localize 的回包里，上面加漂移保护时被删掉了，结果 save 完
        # _keep 再也没被关过 —— 之后所有帧都走下面的兜底，图标一路被推着跑出图外。
        # 回包 result=1 是正路。回包丢了时，保存之后置信度重新起来也算定上，
        # 否则图标永远停在「里程计推算」，置信度已经是 80 也切不到地图真值。
        rose = float(_loc_hold.get("rose_at") or 0.0)
        try:
            mark_at = float((state._save_mark or {}).get("at") or 0.0)
        except (TypeError, ValueError):
            mark_at = 0.0
        if confident and (_reloc_after_save() or rose > mark_at):
            curr = _curr_pose_cached()
            if curr:
                _keep["on"] = False
                _localized_once["on"] = True
                _last_good.update(at=time.time(), x=curr["x"], y=curr["y"], yaw=curr["yaw"])
                _trace("keep off reloc curr=%.3f,%.3f" % (curr["x"], curr["y"]))
                return {
                    "ok": True,
                    "x": curr["x"],
                    "y": curr["y"],
                    "yaw": curr["yaw"],
                    "source": "curr",
                    "frame": "map",
                    "stale": False,
                    "body_vx": float((sample or {}).get("body_vx") or 0.0),
                    "body_vy": float((sample or {}).get("body_vy") or 0.0),
                    "body_wz": float((sample or {}).get("body_wz") or 0.0),
                }
        live = sample
        pose = _pose_from_bridge(live) if live else None
        if pose:
            return pose
        # 没有里程计：就停在保存点上，明确标"还没定上"。
        # 绝不拿遥控指令积分出来的 track 位置当显示 —— 那个是"以为车会怎么走"，
        # 车被人推着走或轮子打滑时和真实位置差几米，画出来就是图标飞出图外。
        held = _live.get("held")
        if held:
            out = dict(held)
            out.update(source="held", stale=True)
            return out
        mark = state._save_mark or _mapping_mark()
        if mark and mark.get("ok"):
            return {"ok": True, "x": mark["x"], "y": mark["y"],
                    "yaw": float(mark.get("yaw") or 0.0), "source": "held", "held": True,
                    "stale": True}

    # 2) 地图系真值：get_curr_pose（定位可用时它就是底图那一套）。
    #    keep 期跳过：这时 curr 还是旧图的，画上去就是"保存后图标跳到另一张图"。
    #    注意用 **即时** confident 判断，不要用带滞回的 loc_ok：置信度已经掉到 0 时，
    #    get_curr_pose 返回的是重定位过程中的漂移值，画出来就是"图标往外飘"。
    if loc_ok and not _keep["on"]:
        curr = _curr_pose_cached()
        ok = bool(curr)
        if curr:
            curr, drifted = _drift_filter(curr, sample, time.time())
            if not drifted:
                _last_good.update(at=time.time(), x=curr["x"], y=curr["y"], yaw=curr["yaw"])
                _remember_map_pose(curr)
            else:
                ok = False
            _localized_once["on"] = True
            return {
                "ok": True,
                "x": curr["x"],
                "y": curr["y"],
                "yaw": curr["yaw"],
                "source": "curr" if ok else "drift",
                "frame": "map",
                "stale": not ok,
                "body_vx": float((sample or {}).get("body_vx") or 0.0),
                "body_vy": float((sample or {}).get("body_vy") or 0.0),
                "body_wz": float((sample or {}).get("body_wz") or 0.0),
            }

    # 2b) 定位丢了（置信度低于下限 / 没有数据）：冻在最后一次好位姿上，明确标 stale。
    #     官方平板就是这么做的（显示"需要重定位"，让用户去重定位），
    #     绝不会拿里程计凑一个"看着还在动"的假地图坐标 —— 那才是图标乱晃的根源。
    if not _keep["on"] and _last_good["at"]:
        return {
            "ok": True,
            "x": _last_good["x"],
            "y": _last_good["y"],
            "yaw": _last_good["yaw"],
            "source": "curr-lost",
            "frame": "map",
            "stale": True,
            "body_vx": float((sample or {}).get("body_vx") or 0.0),
            "body_vy": float((sample or {}).get("body_vy") or 0.0),
            "body_wz": float((sample or {}).get("body_wz") or 0.0),
        }

    # 3) 还没定位过（刚开机 / 刚保存）：odom 取逆就是地图系的那一套（见 _odom_to_map），
    #    数值和之后重定位得到的 get_curr_pose 是同一个点，所以定位上来时图标不跳。
    #    一旦定位成功过就不再走这里：odom 会随轮速漂，取逆只会把图标推得离图越来越远。
    if sample and not _localized_once["on"]:
        pose = _odom_pose(sample)
        pose["x"], pose["y"], pose["yaw"] = _map_from_odom(sample)
        pose["frame"] = "map"
        pose["source"] = "odom"
        return pose

    held = _live.get("held")
    if held:
        return dict(held)
    # 只有"从没定上位过"才会走到这。别说成"里程计没在发"——底盘发的是定位
    # 里程计，没定位就没有，见 _odom_fail_hint。
    return {"ok": False, "error": "还没定上位，取不到定位里程计", "source": "none",
            "hint": "先确认底盘不在受限状态（平板运动限制 / 节能模式 / 充电），再重定位"}


# ---------------------------------------------------------------- 普通模式续定位基线
def _pose_sane(x, y):
    """地图系位姿合不合理。开机头几帧 SLAM 没收敛会吐出几万米的假位姿，
    那种数存下来当基线，下次启动就照着它猜，越猜越远。"""
    limit = float(config.MAP_POSE_ABS_LIMIT)
    return abs(float(x)) <= limit and abs(float(y)) <= limit


def _remember_map_pose(curr):
    """把普通模式下真实的定上位姿存下来（节流 10 秒），供下次启动续定位。

    只存 get_curr_pose 给的**地图系**米制位姿，和高精度那份 hd_last_pose.json
    是两个坐标系，绝不能混用。带 map_id，换图后不会拿旧图的位姿去猜。
    """
    if not _pose_sane(curr.get("x"), curr.get("y")):
        return
    now = time.time()
    if now - float(_map_pose_mark["at"] or 0.0) < 10.0:
        return
    try:
        map_id = int(state._maps.get_curr_map().id)
    except Exception:
        return
    _map_pose_mark["at"] = now
    try:
        with open(config.MAP_LAST_POSE_FILE, "w") as handle:
            json.dump({"map_id": map_id, "x": float(curr["x"]),
                       "y": float(curr["y"]), "yaw": float(curr["yaw"])}, handle)
    except (OSError, KeyError, TypeError, ValueError) as exc:
        _trace("remember map pose: %s" % exc)


def load_map_pose():
    """读普通模式的续定位基线，返回 (x, y, yaw, map_id) 或 None。"""
    try:
        with open(config.MAP_LAST_POSE_FILE) as handle:
            data = json.load(handle)
        x, y = float(data["x"]), float(data["y"])
        if not _pose_sane(x, y):
            # 旧版本存下的垃圾基线，用一次就把车带偏，直接作废。
            drop_map_pose("基线不合理 |%.0f,%.0f| 超上限" % (x, y))
            return None
        return (x, y, float(data.get("yaw") or 0.0), int(data["map_id"]))
    except (OSError, ValueError, TypeError, KeyError):
        return None


def drop_map_pose(reason=""):
    """基线作废（续定位失败 / 换图）。下次启动就别再拿它猜了。"""
    try:
        os.remove(config.MAP_LAST_POSE_FILE)
        if reason:
            _trace("map baseline dropped: %s" % reason)
    except OSError:
        pass


# ---------------------------------------------------------------- 公开
def pose():
    return _pose()


def mapping_mark():
    """建图结束时的位姿（地图系）：保存点 → 保持期推算 → 里程计逆变换。"""
    if state._save_mark and state._save_mark.get("ok"):
        return dict(state._save_mark)
    if _keep["on"]:
        held = _live.get("held")
        if held and held.get("ok"):
            return {
                "ok": True,
                "x": float(held["x"]),
                "y": float(held["y"]),
                "yaw": float(held.get("yaw") or 0.0),
            }
        if _drive["on"]:
            return {
                "ok": True,
                "x": float(_drive["x"]),
                "y": float(_drive["y"]),
                "yaw": float(_drive.get("yaw") or 0.0),
            }
    sample = _fresh_odom()
    if sample:
        mx, my, myaw = _map_from_odom(sample)
        return {"ok": True, "x": mx, "y": my, "yaw": myaw, "odom_x": float(sample["x"]),
                "odom_y": float(sample["y"]), "frame": "map"}
    return _mapping_mark()


def map_origin():
    if not _map_origin["on"]:
        return {"ok": False}
    return {"ok": True, "x": float(_map_origin["x"]), "y": float(_map_origin["y"])}


def loc():
    return _loc()


_load_origin()
_load_save_mark()
_load_cal()
