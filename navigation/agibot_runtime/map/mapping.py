"""建图流程：开始 / 保存 / 取消。

保存时最关键的一步是把结束位姿记成"和栅格同一套"的坐标：轨迹文件刚由
stop_mapping 重写，它的一端就是车现在的位置，直接锚到那里（_saved_mark）。
保存点、之后显示、打点、去点才全部一致。
"""
import time

from ..base import state
from ..pose.frames import (
    _clear_cal,
    _fresh_odom,
    _mapped_odom,
    _persist_origin,
    _persist_save_mark,
    _reset_curr_live,
    _reset_odom_bridge,
    _saved_mark,
    _seed_drive,
    _set_slam_cache,
    _wait_grid_written,
)
from ..base.state import (
    _drive,
    _keep,
    _live,
    _live_lock,
    _localized_once,
    _map_origin,
    _mapping_sign,
    _mark_cache,
    _mirror,
)
from ..base.trace import _trace


def _mapping(op):
    if op == "start":
        _keep["on"] = False
        _drive["on"] = False
        _reset_odom_bridge()
        _mirror["on"] = False
        _map_origin["on"] = False
        _map_origin["x"] = 0.0
        _map_origin["y"] = 0.0
        state._save_mark = None
        _persist_origin()
        _persist_save_mark()
        _live["held"] = None
        state._mapping_active = True
        # 栅格文件只在停建图时重写，记下开始时刻用于判断读到的是不是本次的。
        state._mapping_start = time.time()
        # 新栅格＝另一套坐标，旧的"最后可信位姿"和定位成功标记都作废。
        _reset_curr_live(keep_last_good=False)
        _localized_once["on"] = False
        _mapping_sign.update(v=1.0, src="default")
        _mark_cache.update(at=0.0, value=None)
        # 新建的栅格是另一套原点，旧标定作废。
        _clear_cal("mapping-start")
        try:
            state._slam.start_mapping()
        except Exception as exc:
            state._mapping_active = False
            raise RuntimeError("开始建图失败：%s" % exc) from exc
        slam_state = 0
        for _ in range(25):
            try:
                slam_state = int(state._slam.get_slam_state())
            except Exception:
                slam_state = 0
            _set_slam_cache(slam_state)
            if slam_state == 1:
                break
            time.sleep(0.12)
        if slam_state != 1:
            state._mapping_active = False
            raise RuntimeError("建图没进入进行中（slam_state=%s），稍后再试或检查车上 SLAM" % slam_state)
        odom_ok = False
        for _ in range(30):
            if _fresh_odom():
                odom_ok = True
                break
            time.sleep(0.2)
        out = {"slam_state": slam_state, "odom": odom_ok}
        if not odom_ok:
            # 常见于刚重启：状态已是建图中，但雷达/里程计还没灌进来，页面就会像没扫图。
            out["warn"] = "建图已打开，但里程计还没出来（常见于刚重启，雷达数据未就绪）"
            _trace("mapping start slam=1 but odom missing")
        return out
    elif op == "save":
        # 里程计必须用 /slam/odom，不能用 held（held 可能已是画面坐标，再 display 会双翻）。
        with _live_lock:
            odom_snap = dict(_live.get("odom") or {})
            held_snap = dict(_live.get("held") or {})
        state._mapping_active = False
        _keep["on"] = True
        _mirror["on"] = False
        _reset_curr_live(keep_last_good=False)
        _localized_once["on"] = False
        _mark_cache.update(at=0.0, value=None)
        # 栅格刚被重写，旧标定/旧 curr 都不可信。
        _clear_cal("mapping-save")
        state._slam.stop_mapping()
        # stop_mapping 落盘是异步的，等本次建图的栅格写出来再读轨迹。
        _wait_grid_written()
        if odom_snap.get("ok") or ("x" in odom_snap and "y" in odom_snap):
            ox = float(odom_snap.get("x") or 0.0)
            oy = float(odom_snap.get("y") or 0.0)
            yaw = float(odom_snap.get("yaw") or 0.0)
        elif held_snap.get("ok") or ("x" in held_snap and "y" in held_snap):
            # held 若带 odom_* 用真值，否则当作里程计（兼容旧路径）。
            if held_snap.get("odom_x") is not None:
                ox = float(held_snap["odom_x"])
                oy = float(held_snap["odom_y"])
            else:
                ox = float(held_snap.get("x") or 0.0)
                oy = float(held_snap.get("y") or 0.0)
            yaw = float(held_snap.get("yaw") or 0.0)
        else:
            ox = oy = None
            yaw = 0.0
        if ox is not None:
            # 保存点 = 里程计取逆（见 frames._odom_to_map），和栅格、之后的 curr 同一套。
            # 以前拿 trajectories.txt 的端点当保存点，和地图系差了 0.8m：保存时图标跳一下，
            # 之后用它当锚点的显示/点位也全偏。
            raw_yaw = yaw
            anchor = _saved_mark(ox, oy, yaw)
            x, y, yaw = _mapped_odom(ox, oy, yaw)
            if anchor:
                x, y = float(anchor["x"]), float(anchor["y"])
                _trace("mapping save anchor=%s %.3f,%.3f (odom %.3f,%.3f)"
                       % (anchor["src"], x, y, ox, oy))
            _seed_drive(x, y, yaw)
            held = {
                "ok": True,
                "x": x,
                "y": y,
                "yaw": yaw,
                "source": "held",
                "held": True,
                "odom_x": ox,
                "odom_y": oy,
            }
            state._save_mark = {"ok": True, "x": x, "y": y, "yaw": yaw, "odom_x": ox, "odom_y": oy,
                                "frame": "map", "at": time.time()}
            with _live_lock:
                _live["held"] = held
            # 桥的第二参必须是原始里程计。yaw 此时已取逆成地图系，再送进去会被 _map_from_odom 再反一次，图标转 180° 朝屁股。
            _reset_odom_bridge(state._save_mark, {"x": ox, "y": oy, "yaw": raw_yaw})
            _reset_curr_live(keep_last_good=False)
            _persist_origin()
            _persist_save_mark()
            _trace("mapping save mark odom=%.3f,%.3f yaw=%.3f" % (x, y, yaw))
        else:
            anchor = _saved_mark()
            if anchor:
                _seed_drive(anchor["x"], anchor["y"], float(anchor.get("yaw") or 0.0))
                state._save_mark = {"ok": True, "x": anchor["x"], "y": anchor["y"],
                                    "yaw": float(anchor.get("yaw") or 0.0), "frame": "map",
                                    "at": time.time()}
                _persist_save_mark()
            else:
                _seed_drive()
    elif op == "cancel":
        state._mapping_active = False
        state._mapping_start = 0.0
        _map_origin["on"] = False
        _persist_origin()
        state._slam.cancel_mapping()
    else:
        raise RuntimeError("未知建图操作")
    try:
        slam_state = int(state._slam.get_slam_state())
    except Exception:
        slam_state = 1 if state._mapping_active else 2
    _set_slam_cache(slam_state)
    return {"slam_state": slam_state}
