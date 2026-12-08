"""重发前的独立安全检查：车头正前方近处有没有东西。

**为什么需要它。** 2026-11-03 现场：人站在车前，官方控制器停了一下（避障生效），
随后我们的"被挡住就重发"把同一个目标又发了一次，车直接朝人开了过去。

原因是重发把厂家自己的停车状态清掉了，而重发之后能不能看见人完全取决于两路感知：

  · `mppi_cost_critic` 读的是 `costmap.yaml`（map_type 0），里面唯一的动态障碍源
    是 `point_cloud_layer`，也就是 freespace 点云。**实测这条点云在 1.0m 以内会
    把人整个删掉**（前雷达回报 0.90m，freespace 回报 1.70m，连续 10 帧）；
  · `mppi_pedestrian_obstacles_critic`（唯一的"见人就停"）只存在于
    `mppi_controller_omni_box.yaml`，而 BT 的 ControllerThread 用的是
    `MPPIController` → `mppi_controller_omni.yaml`，**这份里根本没有这个 critic**。

所以重发那一刻，"有没有人"这件事在我们这边是完全没有覆盖的。这里直接从前雷达
原始点自己算一遍：不经过任何 filter、不依赖 freespace、不依赖 OBB。

只读，不下发任何指令：它唯一的权力是"**暂时不许重发**"。
"""
import json
import math
import os
import threading
import time

import numpy as np

from .. import config, viz

# 前雷达相对于 base_link 的外参。优先读标定文件，读不到用出厂默认值
# （实测两者一致，见 /data/parameters/sensor/extrinsic_base_T_chassis_front_lidar.json）。
CALIB = "/data/parameters/sensor/extrinsic_base_T_chassis_front_lidar.json"
DEFAULT_T = (0.1672, 0.20954, 0.32861)
DEFAULT_Q = (0.99683, -8.46e-05, 0.07956, 6.75e-06)

# 走廊的形状。这几个值是实测出来的，不是拍的：
#   无人时车头 ±30° 内最近点稳定在 1.70~1.74m、有效点 110~130 个；
#   人站到 1.0m 时前雷达回报 0.90m。所以 MIN_RANGE 取 0.45、阈值取 1.2 都有余量。
MIN_RANGE = 0.45
MAX_RANGE = 2.50
MIN_Z = 0.10
MAX_Z = 1.90
HALF_ANGLE_DEG = 30.0
# 车体自身（含腰、两轮）在 base_link 下的包围盒，用来剔掉"自己的点"。
ROBOT_HALF_X = 0.90
ROBOT_HALF_Y = 0.45

# 结构：最近距离 + 时间戳 + 这一帧的有效点数（判断"真没东西"还是"点云没来"）。
_reading = {"dist": None, "n": 0, "total": 0, "at": 0.0, "frames": 0}
_lock = threading.Lock()
_started = {"on": False}


def _extrinsic():
    """base_link ← front_lidar 的 (R, t)。算不出来就用默认值，绝不因此崩掉导航。"""
    tx, ty, tz = DEFAULT_T
    w, x, y, z = DEFAULT_Q
    try:
        with open(CALIB) as handle:
            raw = json.load(handle)
        tr = raw.get("translation") or {}
        rot = raw.get("rotation") or {}
        tx = float(tr.get("x", tx))
        ty = float(tr.get("y", ty))
        tz = float(tr.get("z", tz))
        w = float(rot.get("w", w))
        x = float(rot.get("x", x))
        y = float(rot.get("y", y))
        z = float(rot.get("z", z))
    except (OSError, ValueError, TypeError):
        pass
    norm = math.sqrt(w * w + x * x + y * y + z * z) or 1.0
    w, x, y, z = w / norm, x / norm, y / norm, z / norm
    # 四元数 → 旋转矩阵（单位阵起步，逐项填）
    r = np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ], dtype=np.float32)
    return r, np.array([tx, ty, tz], dtype=np.float32)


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


def _on_cloud(msg, _info=None):
    """每帧算一次"车头 ±30° 走廊内最近的水平距离"。

    用 numpy 一次性解释整个 buffer：一条 2 万点的点云，Python 逐点 unpack 要几十
    毫秒，10Hz 下会把导航主线程拖慢；向量化之后是几百微秒。
    """
    try:
        dtype = _field_map(msg)
        if dtype is None:
            return
        buf = np.frombuffer(msg.data, dtype=np.uint8)
        pts = np.ndarray(shape=(len(buf) // int(msg.point_step),),
                         dtype=dtype, buffer=buf,
                         strides=(int(msg.point_step),))
        xyz = np.stack([pts["x"], pts["y"], pts["z"]], axis=1).astype(np.float32)
        xyz = xyz[np.isfinite(xyz).all(axis=1)]
        if not len(xyz):
            return
        rot, trans = _extrinsic()
        # 雷达系 → base_link
        body = xyz @ rot.T + trans
        # 顺手把这一帧交给 3D 预览（/visual）：前雷达只在这里订阅一次，别再建
        # 第二个订阅（GDK 里同话题重复订阅不报错也不回调，实测点云一直空）。
        # viz 自己判断"有没有人在看"，没人看时它第一行就 return，不解析。
        viz.feed(body, "front")
        r = np.hypot(body[:, 0], body[:, 1])
        ang = np.degrees(np.arctan2(body[:, 1], body[:, 0]))
        keep = ((r >= MIN_RANGE) & (r <= MAX_RANGE)
                & (body[:, 2] >= MIN_Z) & (body[:, 2] <= MAX_Z)
                & (np.abs(ang) <= HALF_ANGLE_DEG))
        # 车体自身那一块剔掉（含两轮和腰部），否则永远报 0.3m。
        keep &= ~((np.abs(body[:, 0]) <= ROBOT_HALF_X)
                  & (np.abs(body[:, 1]) <= ROBOT_HALF_Y))
        dist = float(r[keep].min()) if keep.any() else None
        with _lock:
            _reading.update(dist=dist, n=int(keep.sum()), total=int(len(xyz)),
                            at=time.time(), frames=_reading["frames"] + 1)
    except Exception as exc:      # 单帧算错不能把订阅回调打死
        print("guard cloud parse failed: %s" % exc, flush=True)


def start(bus):
    """在 runtime 初始化时挂上订阅。失败只是没有这层保护，不影响导航本身。"""
    if _started["on"] or bus is None:
        return False
    try:
        from agibot_gdk.dds import GDKQoS, GDKQoSDurability, GDKQoSReliability
        import sensor_msgs_pb.msg.PointCloud2_pb2 as pc2

        bus.create_subscriber(
            "/lidar/livox_front", pc2.PointCloud2,
            GDKQoS(depth=5, reliability=GDKQoSReliability.RELIABLE,
                   durability=GDKQoSDurability.VOLATILE),
            _on_cloud)
        _started["on"] = True
        with _lock:
            _reading.update(at=0.0, frames=0)
        return True
    except Exception as exc:
        print("guard subscribe fail: %s" % exc, flush=True)
        return False


def reading():
    """最近一帧的读数，给 /api/state 和日志用。"""
    with _lock:
        out = dict(_reading)
    out["age"] = None if not out["at"] else round(time.time() - out["at"], 2)
    out["blocked"], out["why"] = blocked()
    return out


def blocked(stop_dist=None):
    """车头近处有东西吗？返回 (blocked, 说明)。

    **拿不到新鲜数据时按"有"处理**：这层是重发的最后一道闸，宁可不动也不要闭着眼睛
    再发一次（2026-11-03 撞人的直接原因就是"以为没有人"）。
    """
    if not getattr(config, "GUARD_ON", True):
        return False, "guard 已关闭"
    limit = float(getattr(config, "GUARD_STOP_DIST", 1.2)
                  if stop_dist is None else stop_dist)
    stale = float(getattr(config, "GUARD_STALE_S", 1.0))
    min_pts = int(getattr(config, "GUARD_MIN_FRAME_POINTS", 200))
    with _lock:
        at, dist = _reading["at"], _reading["dist"]
        frames, total = _reading["frames"], _reading["total"]
    if not at or frames <= 0:
        if getattr(config, "GUARD_STALE_BLOCK", True):
            return True, "前雷达还没数据"
        return False, "前雷达还没数据"
    age = time.time() - at
    if age > stale:
        if getattr(config, "GUARD_STALE_BLOCK", True):
            return True, "前雷达 %.1fs 没更新" % age
        return False, "前雷达 %.1fs 没更新" % age
    # 整帧点数太少 = 这一帧本身是坏的（驱动抽风 / 传感器掉线），不能当成"没人"。
    if total < min_pts:
        return True, "前雷达这一帧只有 %d 点，数据不可信" % total
    if dist is None:
        # 帧是好的、走廊里却一个点都没有：说明 2.5m 内确实没东西（Livox 不会
        # 对近处物体漏报），这是"通畅"，不是"看不见"。早先按有障碍处理会把
        # 空旷场地的续跑永久卡死。
        return False, "车头 %.1fm 内没有点（通畅）" % MAX_RANGE
    if dist < limit:
        return True, "车头 %.2fm 有障碍（阈值 %.2fm）" % (dist, limit)
    return False, "车头 %.2fm 通畅" % dist
