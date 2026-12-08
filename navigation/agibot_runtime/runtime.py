"""GDK 初始化、DDS 订阅、全局锁。

所有对外请求都走 `call()`：先确保 GDK 就绪，再拿主锁串行执行。
GDK 的 Python 接口不是线程安全的，遥控 50ms 一次 + 轮询 80ms 一次，
不排队就会出现 Broken promise / future_error。
"""
import threading
import time

import agibot_gdk
import hmi_msgs_pb.hmi_map_pb2 as hmi_map
from agibot_gdk.dds import GDKQoS, GDKQoSDurability, GDKQoSReliability, Node

from .pose import frames

from .base import init_gate, state
from .base.gdk_compat import patch_subscriber_guard
from .motion.chassis import _teleop_pump, _teleop_watch
from .pose.frames import _on_odom
from .pose.localize import _on_cloud, _on_loc_rsp
from .map.maps import _on_grid
from .motion.tuning import _restore_goal_tolerance_files
from .base.trace import _trace


def _init():
    """GDK 初始化（**单飞**）。

    以前这里没有互斥，而 `_call()` 第一句就是它：网页每 400ms 轮询一次 /api/state，
    每个请求一个新线程，于是 `gdk_init()` 会被并发调用好几次 —— 轻则首次可用拖到
    8s，重则进程永久卡死（2026-11-04 现场"重启后一直正在连接"就是这个）。
    现在只有一个线程真正跑 `_init_once()`，其余线程等它结束。
    """
    if state._ready or state._init_error:
        return
    if not init_gate.enter():
        return
    try:
        _init_once()
    finally:
        init_gate.leave()


def _init_once():
    # 必须在建 Node/订阅之前：新版 GDK 收到空 payload 会在回调里抛异常，
    # 异常逃进 C++ 线程会直接 terminate 整个进程（升级后实测必崩）。
    patch_subscriber_guard()
    result = agibot_gdk.gdk_init()
    if result != agibot_gdk.GDKRes.kSuccess:
        state._init_error = f"gdk_init {result}"
        return
    state._pnc = agibot_gdk.Pnc()
    state._slam = agibot_gdk.Slam()
    state._maps = agibot_gdk.Map()
    try:
        # 电量在 Robot 上。拿不到不算致命：/state 只是少了 battery 块。
        state._robot = agibot_gdk.Robot()
    except Exception as exc:
        print("chassis robot: %s" % exc, flush=True)
    try:
        import genie_msgs_pb.msg.GlobalLocalRequest_pb2 as global_loc
        import nav_msgs_pb.msg.OccupancyGrid_pb2 as occupancy

        state._bus = Node("nav_hmi")
        qos = GDKQoS(depth=5)
        state._map_pub = state._bus.create_publisher("/map/update_map_req", hmi_map.UpdateMapInfo, qos)
        state._loc_pub = state._bus.create_publisher("/slam/global_loc_request", global_loc.GlobalLocalRequest, qos)
        state._bus.create_subscriber("/mapping/grid_map", occupancy.OccupancyGrid, qos, _on_grid)
        import genie_msgs_pb.msg.OdomInfo_pb2 as odom_info

        odom_qos = GDKQoS(
            depth=10,
            reliability=GDKQoSReliability.BEST_EFFORT,
            durability=GDKQoSDurability.VOLATILE,
        )
        state._bus.create_subscriber("/slam/odom", odom_info.OdomInfo, odom_qos, _on_odom)
        import genie_msgs_pb.msg.CommonResponse_pb2 as common_rsp

        for rsp_qos in (
            GDKQoS(depth=5, reliability=GDKQoSReliability.RELIABLE, durability=GDKQoSDurability.VOLATILE),
            GDKQoS(depth=5, reliability=GDKQoSReliability.BEST_EFFORT, durability=GDKQoSDurability.VOLATILE),
        ):
            state._bus.create_subscriber("/slam/global_loc_response", common_rsp.CommonResponse, rsp_qos, _on_loc_rsp)
    except Exception as exc:
        print("map publisher: %s" % exc, flush=True)
    try:
        import genie_msgs_pb.msg.CommonRequest_pb2 as common_req
        import sensor_msgs_pb.msg.PointCloud_pb2 as cloud_pb

        if state._bus is not None:
            state._cloud_pub = state._bus.create_publisher("/slam/cloud_pub_request", common_req.CommonRequest, GDKQoS(depth=5))
            for cloud_qos in (
                GDKQoS(depth=5, reliability=GDKQoSReliability.RELIABLE, durability=GDKQoSDurability.VOLATILE),
                GDKQoS(depth=5, reliability=GDKQoSReliability.BEST_EFFORT, durability=GDKQoSDurability.VOLATILE),
            ):
                state._bus.create_subscriber("/slam/2D_cloud", cloud_pb.PointCloud, cloud_qos, _on_cloud)
    except Exception as exc:
        print("cloud preview: %s" % exc, flush=True)
    try:
        # 车体碰撞球集：导航启动时发一次，用来实测 inflation_factor 到底有没有
        # 改变球的大小（这是"参数生效了吗"的地面真相，见 avoid.body_status）。
        import visualization_msgs_pb.msg.MarkerArray_pb2 as marker_array
        from .motion.avoid import _on_sphere

        if state._bus is not None:
            state._bus.create_subscriber("/pnc/robot_sphere_set", marker_array.MarkerArray,
                                         GDKQoS(depth=10), _on_sphere)
    except Exception as exc:
        print("robot sphere set: %s" % exc, flush=True)
    try:
        # 重发前的独立前向校验（只读前雷达原始点，见 motion/guard.py）。
        from .motion import guard
        guard.start(state._bus)
    except Exception as exc:
        print("front guard: %s" % exc, flush=True)
    try:
        # 高精度那套：地图/引导点一次问全，点云单独订阅，别跟普通那套混在一个桶里。
        import genie_msgs_pb.msg.CommonRequest_pb2 as hd_req
        import genie_msgs_pb.msg.CommonResponse_pb2 as hd_rsp
        import genie_msgs_pb.msg.GlobalLocalRequest_pb2 as hd_gl
        import hmi_msgs_pb.hmi_map_pb2 as hd_map
        import sensor_msgs_pb.msg.PointCloud_pb2 as hd_cloud_pb
        from .pose.hdslam import (
            _on_hd_cloud,
            _on_hd_loc_rsp,
            _on_hd_loc_start_rsp,
            _on_hd_loc_stop_rsp,
            _on_hd_map,
            _on_hd_maps,
            _on_hd_mapping_rsp,
            _on_hd_record_rsp,
            _on_hd_state,
            hd_loop,
        )

        if state._bus is not None:
            hd_qos = GDKQoS(depth=5)
            state._hd_map_pub = state._bus.create_publisher("/hd_slam/get_map_req", hd_req.CommonRequest, hd_qos)
            state._hd_maps_pub = state._bus.create_publisher("/hd_map/get_all_maps_req", hd_req.CommonRequest, hd_qos)
            state._hd_loc_pub = state._bus.create_publisher("/hd_slam/global_loc_request", hd_gl.GlobalLocalRequest, hd_qos)
            state._hd_cloud_pub = state._bus.create_publisher("/hd_slam/cloud_pub_request", hd_req.CommonRequest, hd_qos)
            state._hd_mapping_pub = state._bus.create_publisher("/hd_slam/mapping_request", hd_req.CommonRequest, hd_qos)
            state._hd_rec_pub = state._bus.create_publisher("/slam/record_spec_loc_req", hd_req.CommonRequest, hd_qos)
            # 高精度图写点走 /hd_map/update_map_req（hmi_msgs.UpdateMapInfo）。
            # 现场验证：发这条之后平板上能立刻看到新点，说明真正落库的是它。
            # 另一条 /hd_slam/set_map_req 虽然 tagloc 有订阅，但发过去点不进去，别用。
            state._hd_map_upd_pub = state._bus.create_publisher("/hd_map/update_map_req", hd_map.UpdateMapInfo, hd_qos)
            import pnc_msgs_pb.pnc_service_pb2 as pnc_pb

            state._hd_loc_task_pub = state._bus.create_publisher(
                "/pnc/task_service/high_precision_localization_start/request",
                pnc_pb.HighPrecisionLocalizationStartRequest, hd_qos)
            state._hd_loc_stop_pub = state._bus.create_publisher(
                "/pnc/task_service/high_precision_localization_stop/request",
                pnc_pb.HighPrecisionLocalizationStopRequest, hd_qos)
            for hd_sub_qos in (
                GDKQoS(depth=5, reliability=GDKQoSReliability.RELIABLE, durability=GDKQoSDurability.VOLATILE),
                GDKQoS(depth=5, reliability=GDKQoSReliability.BEST_EFFORT, durability=GDKQoSDurability.VOLATILE),
            ):
                state._bus.create_subscriber("/hd_slam/get_map_rsp", hd_map.HmiMapInfo, hd_sub_qos, _on_hd_map)
                state._bus.create_subscriber("/hd_map/get_all_maps_rsp", hd_map.HmiMaps, hd_sub_qos, _on_hd_maps)
                state._bus.create_subscriber("/hd_slam/global_loc_response", hd_rsp.CommonResponse, hd_sub_qos, _on_hd_loc_rsp)
                state._bus.create_subscriber("/hd_slam/2D_cloud", hd_cloud_pb.PointCloud, hd_sub_qos, _on_hd_cloud)
                state._bus.create_subscriber("/hd_slam/mapping_response", hd_rsp.CommonResponse, hd_sub_qos, _on_hd_mapping_rsp)
                state._bus.create_subscriber("/hd_slam/state", hd_rsp.CommonResponse, hd_sub_qos, _on_hd_state)
                state._bus.create_subscriber("/slam/record_spec_loc_rsp", hd_rsp.CommonResponse, hd_sub_qos, _on_hd_record_rsp)
                state._bus.create_subscriber(
                    "/pnc/task_service/high_precision_localization_start/response",
                    pnc_pb.HighPrecisionLocalizationStartResponse, hd_sub_qos, _on_hd_loc_start_rsp)
                state._bus.create_subscriber(
                    "/pnc/task_service/high_precision_localization_stop/response",
                    pnc_pb.HighPrecisionLocalizationStopResponse, hd_sub_qos, _on_hd_loc_stop_rsp)
            threading.Thread(target=hd_loop, daemon=True).start()
    except Exception as exc:
        print("hd slam: %s" % exc, flush=True)
    try:
        # 3D 预览（/visual）的两路雷达订阅。只读、独立于 guard：它只往 viz 喂点，
        # 不参与"车头有没有人"的判断（那段逻辑只认前雷达，见 motion/guard.py）。
        from . import pointcloud

        pointcloud.start(state._bus)
    except Exception as exc:
        print("pointcloud preview: %s" % exc, flush=True)
    time.sleep(2)
    state._ready = True
    try:
        _restore_goal_tolerance_files()
    except Exception as exc:
        _trace("goal_tol restore on init: %s" % exc)
    try:
        # 恢复上次选的导航模式（模式只存在内存里，重启不还原的话每次都退回普通）。
        from .motion.navigation import _load_nav_mode, set_nav_mode

        _load_nav_mode()
        state._nav_mode["restored"] = True
        if state._nav_mode["precision"]:
            set_nav_mode(True)
            _trace("nav_mode restored: precision")
    except Exception as exc:
        state._nav_mode["restored"] = True      # 读不到也放行，别把续定位永久卡住
        _trace("nav_mode restore: %s" % exc)
    threading.Thread(target=_teleop_watch, daemon=True).start()
    threading.Thread(target=_teleop_pump, daemon=True).start()


def _call(fn):
    _init()
    if state._init_error:
        raise RuntimeError(state._init_error)
    with state._lock:
        return fn()


def _call_teleop(fn):
    """遥控 twist 快路径：只拿 _teleop_lock，不跟 /api/state 轮询抢主锁。

    主锁里有 get_curr_pose 这类可能慢上几百毫秒的 GDK 调用，twist 排队排到
    超过看门狗时限就会被自动刹车，车就一顿一顿的。
    """
    _init()
    if state._init_error:
        raise RuntimeError(state._init_error)
    with state._teleop_lock:
        return fn()


# 标定线程要拿主锁，但不能反向 import 初始化模块，这里注入。
frames._set_executor(_call)


def init():
    _init()


def fail(message):
    state._init_error = message


def ready():
    return state._ready


def usable():
    """能不能安全调 GDK（初始化跑完了，不管成功还是失败）。

    网页用它做快速失败：初始化期间直接回 503 "starting"，别去抢主锁。
    """
    return init_gate.usable()


def error():
    return state._init_error


def call(fn):
    return _call(fn)


def call_teleop(fn):
    return _call_teleop(fn)
