"""立体点云预览（/visual）：把雷达原始 3D 点搅成浏览器能画的一坨。

为什么不复用 `/slam/2D_cloud`：那是 freespace 的**贴地点**，高度全丢了，看不出
桌子、人、货架这些立体东西；厂家运维界面看的正是原始 3D 点。

两路雷达分桶：`/lidar/livox_front` 和 `/lidar/livox_back`（注意是 back 不是 rear，
当初照猜的名字探 `_rear` 探空过一整天）。分开是因为页面上要能各自开关、各自报
数据年龄 —— 后向点断了得看得出来是断在哪一路。

**总开关 `enabled`**：默认开，`config/navigation.json` 里
`agibot.viz.enabled=false` 就整块关掉 —— 不订后雷达、不解析前雷达、接口全 204。
这个进程和厂家的 quark_navigation 抢 1~2 核（见 navigation.json 的 cpu 项），
不想让可视化占资源时关这里，别的功能一点不受影响。

CPU：**开着的状态下也只在有人看的时候算**。网页每 200ms 拉一次
`/navigation/pointcloud`，拉过就记 6 秒"有人在看"；没人看时回调第一行 return。
"""
import struct
import threading
import time

import numpy as np

VOXEL = 0.08          # 体素降采样边长（米）。8cm 下 2 万点 ≈ 1 万点，形状还看得清，
                      # 再细就是拿带宽换细节：每 200ms 一帧，1 点 12 字节
RANGE = 15.0          # 只留车周 15m
Z_MIN, Z_MAX = -0.9, 4.0
SELF_RADIUS = 0.55    # base_link 半径内算"自己"：不然云中间永远糊着车壳
KEEP_FRAMES = 3       # 合并最近 3 帧（~0.3s）：静止时点更密，走动时几乎没有拖影
MAX_POINTS = 24000    # 单路一帧 288KB，5Hz ≈ 1.4MB/s；两路都开约 2.8MB/s
TTL = 6.0             # 最后一次拉取后多久算"没人看"
SOURCES = ("front", "back")

# 3D 代价图（/navigation/costmap3d）的栅格。0.1m 一格、±8m → 160×160 格，
# 转成顶点网格是 161×161。和厂家的观感对上就够了，再细一帧就要几百 KB。
#
# **高度带是硬阈值，不是裁剪**：只有 z_min ≤ z ≤ z_max 的点才参与计算。
# 天花板、灯、吊牌、横梁都在带外，直接不进来 —— 之前只把高度 clip 到 2.5m，
# 结果整片天花板被当成 2.5m 高的墙立在图上（这就是你看到的那团平顶）。
# 现场可调：config/navigation.json 的 agibot.viz.costmap。
COST_DEFAULTS = {
    "res": 0.1,        # 栅格边长（米）
    "half": 8.0,       # 边长的一半：±8m 的方框
    "z_min": 0.10,     # 低于这个算地面噪点。车体最低点约 0.05m
    # 上沿用**车体高度**：厂家那个 3D 代价图也只算到车身高度，高过车顶的东西
    # （天花板、吊灯、横梁、门楣）本来就走不过去，算进来只会让图上多一片假墙。
    "z_max": 1.60,
    "inflate": 0.50,   # 山包半径（米）：超过这个距离代价归零、高度落地
}
_opts = dict(COST_DEFAULTS)

_lock = threading.Lock()
_frames = {src: [] for src in SOURCES}      # src → [(stamp, ndarray[N,3])]
_state = {
    src: {"touch": 0.0, "at": 0.0, "n": 0, "frames": 0, "cost_ms": 0.0}
    for src in SOURCES
}
_cost_at = {"at": 0.0, "ms": 0.0}
_enabled = {"on": True}


def enabled():
    return _enabled["on"]


def set_enabled(on):
    """总开关。关掉之后 feed/snapshot 全是空操作，订阅也不会建立。"""
    _enabled["on"] = bool(on)
    return _enabled["on"]


def set_options(**kw):
    """覆盖代价图参数（高度带、山包半径、栅格）。只认已知键，非法值退回默认。"""
    for key, value in (kw or {}).items():
        if key not in COST_DEFAULTS or value is None:
            continue
        try:
            num = float(value)
        except (TypeError, ValueError):
            continue
        # 高度带反了就换回来；半边长必须为正，否则整张图退化成一个点
        if key in ("res", "half", "inflate") and num <= 0:
            continue
        _opts[key] = num
    if _opts["z_min"] >= _opts["z_max"]:
        _opts["z_min"], _opts["z_max"] = _opts["z_max"], _opts["z_min"]
    return dict(_opts)


def options():
    """当前代价图参数。页面滑块读这个当前值，不触发任何计算。"""
    return dict(_opts)


def watching(src):
    return time.time() - _state[src]["touch"] < TTL


def _voxel(pts):
    """体素降采样。打包成 int64 一次 unique，比 unique(axis=0) 快一个量级。"""
    key = np.floor(pts / VOXEL).astype(np.int64)
    packed = (key[:, 0] << 42) | ((key[:, 1] + (1 << 20)) << 21) | (key[:, 2] + (1 << 20))
    _, idx = np.unique(packed, return_index=True)
    return pts[idx]


def feed(body, src="front"):
    """雷达回调每帧调它。body 是 base_link 下的 xyz（float32, N×3）。"""
    if not _enabled["on"] or src not in _frames or not watching(src):
        return
    started = time.time()
    pts = np.asarray(body, dtype=np.float32)
    if len(pts) < 10:
        return
    r = np.hypot(pts[:, 0], pts[:, 1])
    keep = (r < RANGE) & (pts[:, 2] > Z_MIN) & (pts[:, 2] < Z_MAX) & (r > SELF_RADIUS)
    pts = _voxel(pts[keep])
    if not len(pts):
        return
    with _lock:
        buf = _frames[src]
        buf.append((started, pts))
        del buf[:-KEEP_FRAMES]
        _state[src].update(at=started, n=int(len(pts)),
                           frames=_state[src]["frames"] + 1,
                           cost_ms=round((time.time() - started) * 1000, 2))


def snapshot(src="front"):
    """返回 (二进制包, 元信息)。包 = 8 字节头（点数、数据年龄 ms）+ float32 xyz。"""
    if not _enabled["on"] or src not in _frames:
        return b"", {"ok": False, "error": "disabled or unknown source"}
    _state[src]["touch"] = time.time()
    with _lock:
        frames = list(_frames[src])
        touch_at = _state[src]["at"]
    if not frames:
        return b"", {"ok": False, "watching": True}
    pts = _voxel(np.concatenate([f for _, f in frames], axis=0))
    if len(pts) > MAX_POINTS:
        pts = pts[np.random.default_rng(0).choice(len(pts), MAX_POINTS, replace=False)]
    age_ms = int(max(0.0, (time.time() - touch_at) * 1000))
    head = struct.pack("<II", len(pts), age_ms)
    return head + pts.astype(np.float32).tobytes(), {
        "ok": True, "source": src, "count": int(len(pts)), "age_ms": age_ms,
    }


# ---------------------------------------------------------------- 3D 代价图
def _distance_cells(mask):
    """到最近障碍格的近似距离（格），chamfer 两遍扫描。

    只在 160×160 上跑，横向用 `minimum.accumulate` 向量化、纵向才逐行循环，
    实测 4~6ms。真拿 scipy 的 distance_transform_edt 也行，但车上没装 scipy，
    为了这一个函数拖一个依赖不值得。
    """
    big = 1e6
    dist = np.where(mask, 0.0, big)
    height, width = dist.shape
    idx = np.arange(width, dtype=np.float32)

    def sweep(rows, delta):
        for y in rows:
            dist[y] = np.minimum(dist[y], dist[y + delta] + 1.0)
            row = dist[y]
            # 横向：min_j(row[j] + |i-j|)，两遍 accumulate 就能求完
            left = np.minimum.accumulate(row - idx) + idx
            right = (np.minimum.accumulate((row + idx)[::-1])[::-1]) - idx
            dist[y] = np.minimum(left, right)

    sweep(range(1, height), -1)                    # 上→下
    sweep(range(height - 2, -1, -1), 1)            # 下→上
    return dist


def _soften(grid, weight=0.28):
    """3×3 均值与原值混合，把格子的台阶磨圆。

    只混 28%，而且和原值取较大者的一部分：平坦的顶部邻域相同、混了也不掉，
    只有斜坡/拐角处被抹圆。纯均值会把 2.2m 的细墙压成 0.2m（踩过的坑）。
    """
    pad = np.pad(grid, 1, mode="edge")
    acc = np.zeros_like(grid)
    for dy in (0, 1, 2):
        for dx in (0, 1, 2):
            acc += pad[dy:dy + grid.shape[0], dx:dx + grid.shape[1]]
    avg = acc / 9.0
    return np.maximum(grid * (1.0 - weight) + avg * weight, grid * 0.82).astype(np.float32)


def _sprout(heights, steps, res):
    """把每格障碍高度向外"长"出去，形成一个个独立的小山包。

    做法是 8 邻域逐步取最大（每步乘一个略小于 1 的系数），等价于
    `h[i] = max over 附近障碍 (h_obs × 逐步衰减)`。障碍重叠时取高的那个，
    所以两个货架靠得近会并成一座大山，离得远各自独立 —— 和厂家那个观感一致。
    """
    cells = heights.shape[0]
    oct_offsets = (
        (0, 1, 0.96), (1, 0, 0.96), (0, -1, 0.96), (-1, 0, 0.96),
        (1, 1, 0.93), (1, -1, 0.93), (-1, 1, 0.93), (-1, -1, 0.93),
    )
    grown = heights
    for _ in range(max(1, steps)):
        pad = np.pad(grown, 1, mode="constant")
        out = grown.copy()
        for dy, dx, k in oct_offsets:
            out = np.maximum(out, pad[1 + dy:1 + dy + cells, 1 + dx:1 + dx + cells] * k)
        grown = out
    return grown


def costmap3d():
    """返回 (二进制包, 元信息)。

    数据从**实时点云**现算，不是厂家内部的代价图 —— 车上没有那个话题（探过
    `/pnc/cost_map`、`/planning/costmap` 等 13 个名字全空）。这里做的是等价物：

    1. 只取**高度带内**的点（`z_min..z_max`）：天花板、吊灯、横梁直接不进来；
    2. 10cm 每格取带内最高点当障碍高度，地面噪点（< z_min）扔掉；
    3. 障碍高度向外"长"成小山包，并按到最近障碍的距离收边，到 `inflate` 归零；
    4. 代价 = 1 - dist/inflate，红→橙→黄→灰。

    包格式：`<4sHHfff` = magic("C3D1"), nx, ny, res, ox, oy
            + float32 heights[nx*ny]（行主序，y 在外）
            + uint8  costs[nx*ny]
    """
    if not _enabled["on"]:
        return b"", {"ok": False, "error": "disabled"}
    started = time.time()
    for src in SOURCES:
        _state[src]["touch"] = started     # 要代价图就等于也在看点云
    with _lock:
        blocks = [f for src in SOURCES for _, f in _frames[src]]
    if not blocks:
        return b"", {"ok": False, "reason": "no points"}
    pts = np.concatenate(blocks, axis=0)

    opts = dict(_opts)
    res = float(opts["res"])
    half = float(opts["half"])
    z_min, z_max = float(opts["z_min"]), float(opts["z_max"])
    inflate = float(opts["inflate"])

    # 高度带：这一步就是"厂家的高度阈值"。带外的点完全不参与，
    # 不是把高度压到 z_max 了事 —— 那样天花板会变成一堵 2m 高的墙。
    keep = (pts[:, 2] >= z_min) & (pts[:, 2] <= z_max)
    pts = pts[keep]
    if len(pts) < 5:
        return b"", {"ok": False, "reason": "no points in height band",
                     "z_min": z_min, "z_max": z_max}

    cells = int(round(2 * half / res))
    origin = -half
    gx = np.clip(((pts[:, 0] - origin) / res).astype(np.int32), 0, cells - 1)
    gy = np.clip(((pts[:, 1] - origin) / res).astype(np.int32), 0, cells - 1)

    # 每格最高点：np.maximum.at 是唯一"按索引取最大"的向量化写法
    height = np.full((cells, cells), -1e3, dtype=np.float32)
    np.maximum.at(height, (gy, gx), pts[:, 2])
    obstacle = height > -1e2
    h_obs = np.where(obstacle, np.clip(height, 0.0, z_max), 0.0).astype(np.float32)

    dist_m = _distance_cells(obstacle) * res
    cost = np.clip(1.0 - dist_m / inflate, 0.0, 1.0)

    # 山包：先向外长（保峰，细墙不会被抹平），再按精确距离收边。
    # 收边用 0.75 次幂，边缘落得比直线缓一点，看着是圆润的包而不是锥子。
    steps = max(1, int(np.ceil(inflate / res)))
    surface = _sprout(h_obs, steps, res)
    surface *= np.clip(1.0 - dist_m / inflate, 0.0, 1.0) ** 0.75
    surface = _soften(surface.astype(np.float32))

    # 格心 → 顶点：nx=ny=cells+1。顶点取周围 4 格的**最大值**，保峰不塌。
    padded_h = np.pad(surface, ((1, 1), (1, 1)), mode="edge")
    padded_c = np.pad(cost, ((1, 1), (1, 1)), mode="edge")
    width = cells + 1
    vert_h = np.zeros((width, width), dtype=np.float32)
    vert_c = np.zeros((width, width), dtype=np.float32)
    for dy in (0, 1):
        for dx in (0, 1):
            vert_h = np.maximum(vert_h, padded_h[dy:dy + width, dx:dx + width])
            # 代价也取 max：墙只有一格宽，取均值会把 1.0 摊成 0.5，
            # 地图上就看不到红色的"贴身"那圈了。
            vert_c = np.maximum(vert_c, padded_c[dy:dy + width, dx:dx + width])

    nx = ny = width
    head = struct.pack("<4sHHfff", b"C3D1", nx, ny, res, origin, origin)
    body = vert_h.astype(np.float32).tobytes() + np.clip(vert_c * 255.0, 0, 255).astype(np.uint8).tobytes()
    _cost_at.update(at=started, ms=round((time.time() - started) * 1000, 2))
    return head + body, {
        "ok": True, "nx": nx, "ny": ny, "res": res, "origin": origin,
        "points": int(len(pts)), "ms": _cost_at["ms"],
        "z_min": z_min, "z_max": z_max, "inflate": inflate,
    }


def state():
    return {
        "enabled": _enabled["on"],
        "sources": {src: dict(v, watching=watching(src)) for src, v in _state.items()},
        "costmap": dict(_cost_at),
        "opts": dict(_opts),
    }
