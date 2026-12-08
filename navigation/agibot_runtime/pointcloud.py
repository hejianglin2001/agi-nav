"""两路雷达 → 可视化。**只读**，不参与任何导航判据。

为什么单独一个模块而不是塞进 `motion/guard.py`：guard 是"车头有没有人"的安全闸，
它的订阅、外参、走廊参数都只对**前**雷达有意义。把后雷达往里塞，早晚会有人顺手
把后向点算进"车头最近距离"，那就是第二次 2026-11-03。

所以这里自己订阅、自己转 base_link，转完只交给 `viz`。guard 完全不知道有这回事。

雷达话题名是踩出来的，不要再猜：
  · 前 `/lidar/livox_front`  ✅
  · 后 `/lidar/livox_back`   ✅（**不是** `_rear`、不是 `_back_lidar`）
  · 左/右：这台车没有

外参读不到就**不建这一路**：宁可少一路点云，也不要拿一个猜的平移把整片墙糊到
车后面去。
"""
import json
import math
import threading

import numpy as np

from . import viz

CALIB = {
    "back": "/data/parameters/sensor/extrinsic_base_T_chassis_back_lidar.json",
}
TOPIC = {
    # 前雷达**不在这里订阅**：`motion/guard.py` 已经在订阅 `/lidar/livox_front`
    # 并转好 base_link，它算完自己的走廊距离顺手交给 viz。同一个话题在 GDK 里
    # 建第二个订阅不报错、但回调不来（实测 204 一直空），别试第二遍。
    "back": "/lidar/livox_back",
}

_started = {"on": False}
_lock = threading.Lock()
_status = {src: {"topic": TOPIC[src], "ok": False, "why": "未订阅", "frames": 0}
           for src in TOPIC}


def _rt(path):
    """读 base_link ← lidar 的 (R, t)。读不到返回 None，调用方据此跳过这一路。"""
    try:
        with open(path) as handle:
            raw = json.load(handle)
    except (OSError, ValueError):
        return None
    tr = raw.get("translation") or {}
    rot = raw.get("rotation") or {}
    try:
        t = np.array([float(tr["x"]), float(tr["y"]), float(tr["z"])], dtype=np.float32)
        w, x, y, z = (float(rot["w"]), float(rot["x"]), float(rot["y"]), float(rot["z"]))
    except (KeyError, TypeError, ValueError):
        return None
    norm = math.sqrt(w * w + x * x + y * y + z * z) or 1.0
    w, x, y, z = w / norm, x / norm, y / norm, z / norm
    r = np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ], dtype=np.float32)
    return r, t


def _field_map(msg):
    """PointCloud2 → 结构化 dtype。字段偏移/类型都按消息里报的来，不写死。"""
    fmt = {1: "i1", 2: "u1", 3: "i2", 4: "u2", 5: "i4", 6: "u4", 7: "f4", 8: "f8"}
    names, formats, offsets = [], [], []
    for f in msg.fields:
        code = fmt.get(int(f.datatype))
        if not code:
            continue
        names.append(f.name)
        formats.append(code)
        offsets.append(int(f.offset))
    if not {"x", "y", "z"} <= set(names) or msg.point_step <= 0:
        return None
    return np.dtype({"names": names, "formats": formats,
                     "offsets": offsets, "itemsize": int(msg.point_step)})


def _make_cb(src, rot, trans):
    def callback(msg, _info=None):
        if not viz.watching(src):
            return
        try:
            dtype = _field_map(msg)
            if dtype is None:
                return
            buf = np.frombuffer(msg.data, dtype=np.uint8)
            pts = np.ndarray(shape=(len(buf) // int(msg.point_step),), dtype=dtype,
                             buffer=buf, strides=(int(msg.point_step),))
            xyz = np.stack([pts["x"], pts["y"], pts["z"]], axis=1).astype(np.float32)
            xyz = xyz[np.isfinite(xyz).all(axis=1)]
            if not len(xyz):
                return
            viz.feed(xyz @ rot.T + trans, src)
            with _lock:
                _status[src]["frames"] += 1
        except Exception as exc:      # 单帧算错不能把订阅打死
            print("pointcloud %s parse failed: %s" % (src, exc), flush=True)
    return callback


def start(bus):
    """runtime 初始化时挂上。任何一路失败都只是少一路，不影响导航。"""
    if _started["on"] or bus is None:
        return False
    if not viz.enabled():
        # 总开关关掉时**连订阅都不建**：DDS 侧每帧 2 万点的反序列化是要钱的。
        print("pointcloud preview disabled by config (agibot.viz.enabled=false)", flush=True)
        return False
    try:
        from agibot_gdk.dds import GDKQoS, GDKQoSDurability, GDKQoSReliability
        import sensor_msgs_pb.msg.PointCloud2_pb2 as pc2
    except Exception as exc:
        print("pointcloud subscribe fail: %s" % exc, flush=True)
        return False

    for src, topic in TOPIC.items():
        extrinsic = _rt(CALIB[src])
        if extrinsic is None:
            with _lock:
                _status[src].update(why="外参读不到 %s" % CALIB[src])
            continue
        rot, trans = extrinsic
        try:
            bus.create_subscriber(
                topic, pc2.PointCloud2,
                GDKQoS(depth=5, reliability=GDKQoSReliability.RELIABLE,
                       durability=GDKQoSDurability.VOLATILE),
                _make_cb(src, rot, trans))
            with _lock:
                _status[src].update(ok=True, why="ok")
        except Exception as exc:
            with _lock:
                _status[src].update(why="订阅失败 %s" % exc)
    _started["on"] = True
    return True


def status():
    with _lock:
        return {src: dict(v) for src, v in _status.items()}
