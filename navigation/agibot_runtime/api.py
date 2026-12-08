"""网页（server.py）用的公开接口。

只做转发和错误包装，不放业务逻辑；/api/work 的 op 分发也在这里。
"""
from .base import state
from .motion.avoid import avoid_apply, avoid_status, set_3d, set_body_radius, tune_inflation
from .motion.chassis import _nav_stop, teleop, teleop_state
from .pose.frames import _clear_cal, _task, loc, map_origin, mapping_mark, pose, pose_cal, set_pose_cal, slam_state
from .pose.hdslam import (
    hd_cloud,
    hd_loc_start,
    hd_loc_stop,
    hd_map_png,
    hd_map_state,
    hd_mapping,
    hd_mapping_state,
    hd_maps_state,
    hd_add_point,
    hd_edit_point,
    hd_relocalize,
    hd_remove_point,
)
from .pose.localize import _cloud_pub_cmd, _relocalize, await_reloc, cloud_state, reloc_state
from .map.mapping import _mapping
from .map.maps import _map_detail, _map_list, _map_png, _remove_map, _switch, current_map, live_meta, live_png
from .motion.navigation import (
    _goto, _goto_hd, arrive_state, nav_mode, point_check, scan_hd_points, set_nav_mode,
)
from .map import hdmap_admin
from .map.points import _add_point, _edit_point, _remove_point
from .base.trace import _trace, read_logs
from .motion.tuning import micro_status, nav_speed, set_nav_speed, set_micro


def guard_state():
    """前向校验的当前读数：网页上能直接看到"车头 0.8m 有人"这类判断，
    排查"为什么车不肯继续走"时不用再翻日志。"""
    from .motion import guard
    return guard.reading()


def task():
    return _task()


def pose_cal_state():
    return pose_cal()


def resume_state():
    """开机续定位的状态（整个进程只补一次）。普通/高精度共用这一份提示。"""
    return {
        "done": bool(state._hd_resume["done"]),
        "note": str(state._hd_resume.get("note") or ""),
        "precision": bool(state._nav_mode["precision"]),
    }


def state_view(include_hd: bool = True):
    """8877 网页 /api/state 的那一份读数。

    8001 的 /navigation/view 也用它：工作台要的字段和网页完全一致，在这里维护
    一份，避免两边各拼一套、久了就对不上（现场报过定位/限速在 8876 上是空值）。

    `include_hd=False` 给 8001 用：工作台只做普通图，高精度那几块（HD 图、
    HD 建图、tagloc 状态）它不消费，问一次还会额外给 tagloc 加负载。
    """
    pose_view = dict(pose())
    # 工作台按 map 系画位姿；普通图就是 map。stale 让页面区分"没定上"和"数据旧了"。
    pose_view.setdefault("frame", "map")
    pose_view.setdefault("stale", not pose_view.get("ok"))
    loc_view = dict(loc())
    loc_view.setdefault("confidence", 0)          # 取不到里程计时也要有个数，别给 null
    mode = nav_mode()
    body = {
        "task": task(),
        "teleop": teleop_state(),
        "slam_state": slam_state(),
        "pose": pose_view,
        "mapping_pose": mapping_mark(),
        "map_origin": map_origin(),
        "loc": loc_view,
        "live": live_meta(),
        "cloud": cloud_state(),
        "reloc": reloc_state(),
        "resume": resume_state(),
        "current_map": current_map(),
        "nav_speed": nav_speed(),
        "micro": micro_status(),
        # 模式只留一个布尔量：工作台要据此禁用按钮，但不要 hd_points 这些。
        "nav_mode": {"precision": bool((mode or {}).get("precision"))},
        "arrive": arrive_state(),
        "pose_cal": pose_cal_state(),
        "avoid": avoid_status(),
        "guard": guard_state(),
    }
    if include_hd:
        body["nav_mode"] = mode
        body["hd"] = hd_map_state()
        body["hd_maps"] = hd_maps_state()
        body["hd_mapping"] = hd_mapping_state()
    return body


def map_list():
    return _map_list()


def map_png(map_id):
    return _map_png(map_id)


def map_detail(map_id):
    return _map_detail(map_id)


def work(op, body):
    try:
        if op == "mapping":
            out = _mapping(body.get("action"))
            _trace("work mapping action=%s out=%s" % (body.get("action"), out))
            return out
        if op == "relocalize":
            # has_pose 决定是「按给定点做位姿匹配」还是「全局盲搜」。工作台只传了
            # x/y/yaw、没传这个开关时，以前一律当 false 走盲搜 —— 看起来就是
            # "我明明在地图上点了位置，重定位却不动/定不上"。给了坐标就按给坐标来。
            has_pose = body.get("has_pose")
            if has_pose is None:
                has_pose = body.get("x") is not None and body.get("y") is not None
            return _relocalize(body.get("x", 0), body.get("y", 0), body.get("yaw", 0),
                               bool(has_pose), body.get("map_id"))
        if op == "cloud":
            # 高精度模式下面板显示的是 HD 点云（/hd_slam/2D_cloud），开关也得打那条。
            if state._nav_mode["precision"]:
                return hd_cloud(body.get("action"))
            return _cloud_pub_cmd(body.get("action"))
        if op == "switch":
            out = _switch(body.get("map_id"))
            # 换图后 odom↔map 的关系可能变，旧标定作废；下次定位成功自动重学。
            _clear_cal("map-switch")
            _trace("work switch map=%s -> %s" % (body.get("map_id"), out))
            return out
        if op == "remove_map":
            out = _remove_map(body.get("map_id"))
            _trace("work remove_map id=%s" % body.get("map_id"))
            return out
        if op == "goto":
            return _goto(body.get("map_id"), body.get("point_id"))
        if op == "goto_hd":
            out = _goto_hd(body.get("point_id"))
            _trace("work goto_hd point=%s -> %s" % (body.get("point_id"), out.get("tag")))
            return out
        if op == "nav_mode":
            return set_nav_mode(body.get("precision"))
        if op == "hd_scan":
            return scan_hd_points()
        if op == "hd_map_switch":
            return hdmap_admin.switch_map(body.get("map_id"))
        if op == "hd_map_remove":
            return hdmap_admin.remove_map(body.get("map_id"))
        if op == "hd_cloud":
            return hd_cloud(body.get("action"))
        if op == "hd_mapping":
            return hd_mapping(body.get("action"))
        if op == "hd_loc_start":
            return hd_loc_start()
        if op == "hd_loc_stop":
            return hd_loc_stop()
        if op == "reloc_hd":
            return hd_relocalize(
                body.get("x", 0), body.get("y", 0), body.get("yaw", 0),
                bool(body.get("has_pose", True)),
            )
        if op == "nav_stop":
            out = _nav_stop()
            _trace("work nav_stop out=%s" % out)
            return out
        if op == "point":
            map_id = body.get("map_id")
            # 高精度模式的点写另一张库（/hd_map/update_map_req），消息类型跟普通点相同。
            # 以前一律发普通那条，所以在高精度图上打的点写进了普通图，界面上看不见。
            # 注意两套地图 id 会重号（图 2 同时存在），只能信前端传的 hd 标记，不能靠 id 猜。
            if body.get("hd"):
                return hd_add_point(
                    body.get("x"), body.get("y"), body.get("yaw", 0),
                    body.get("name", ""),
                )
            return _add_point(
                map_id,
                body.get("x"),
                body.get("y"),
                body.get("yaw"),
                body.get("name", ""),
                body.get("type", 0),
                body.get("frame", "page"),
            )
        if op == "point_remove":
            if body.get("hd"):
                return hd_remove_point(body.get("point_id"))
            return _remove_point(body.get("map_id"), body.get("point_id"))
        if op == "point_edit":
            name = body.get("name")
            yaw = body.get("yaw")
            if body.get("hd"):
                return hd_edit_point(body.get("point_id"), name, yaw)
            return _edit_point(body.get("map_id"), body.get("point_id"), name, yaw)
        if op == "nav_speed":
            return set_nav_speed(body.get("vx", state._nav_speed["vx"]))
        if op == "point_check":
            # 只读诊断：这个点为什么去不了。不碰底盘、不发任务。
            return point_check(body.get("map_id"), body.get("point_id"))
        if op == "micro":
            # 二次微调总开关：只改我们自己的分支，不碰厂家配置、不重启任何进程。
            return set_micro(body.get("on", not state._micro["on"]))
        if op == "pose_cal":
            return set_pose_cal(body.get("action"))
        if op == "avoid":
            out = avoid_apply(body.get("mode"), body.get("radius"))
            _trace("work avoid mode=%s out=%s" % (body.get("mode"), {k: out.get(k) for k in ("mode", "changed", "restart")}))
            return out
        if op == "avoid_body":
            out = set_body_radius(body.get("radius"), body.get("factor"))
            _trace("work avoid_body radius=%s factor=%s -> %s"
                   % (body.get("radius"), body.get("factor"),
                      {k: out.get(k) for k in ("changed", "restart")}))
            return out
        if op == "avoid_tune":
            out = tune_inflation(body.get("factor"), body.get("radius"))
            _trace("work avoid_tune factor=%s radius=%s -> %s"
                   % (body.get("factor"), body.get("radius"),
                      {k: out.get(k) for k in ("changed", "restart")}))
            return out
        if op == "avoid_3d":
            on = bool(body.get("on"))
            out = set_3d(on)
            _trace("work avoid_3d on=%s -> %s"
                   % (on, {k: out.get(k) for k in ("changed", "restart")}))
            return out
        raise RuntimeError("unknown op")
    except Exception as exc:
        _trace("work fail op=%s err=%s body=%s" % (op, exc, {k: body.get(k) for k in ("map_id", "point_id", "action", "name", "x", "y", "vx")}))
        raise
