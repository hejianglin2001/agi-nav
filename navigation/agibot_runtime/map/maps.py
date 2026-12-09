"""地图：列表/详情、底图 PNG、实时栅格预览。

底图和实时栅格都不做坐标翻转（右 +X、上 +Y），网页按同一套 viewPixel 叠点位。
"""
import os
import time

from .. import config

from ..base import state
from ..base.pngcodec import COLORS, UNKNOWN, _occupancy_png, _png_encode, _png_rows, _png_size
from .points import _label, _point_names, _stored_xy
from ..base.state import _live, _live_lock, _maps_cache, _png_cache
from ..base.trace import _trace


def _map_name(item):
    return {"id": item.id, "name": item.name, "current": bool(item.is_curr_map)}


def _map_list():
    now = time.time()
    if _maps_cache["value"] and now - _maps_cache["at"] < config.MAPS_CACHE_TTL:
        return dict(_maps_cache["value"])
    try:
        current = state._maps.get_curr_map()
        value = {"current": _map_name(current), "maps": [_map_name(item) for item in state._maps.get_all_map()]}
    except Exception as exc:
        msg = str(exc)
        if ("Broken promise" in msg or "future_error" in msg) and _maps_cache["value"]:
            return dict(_maps_cache["value"])
        raise
    _maps_cache["at"] = now
    _maps_cache["value"] = value
    return dict(value)


def _remove_map(map_id):
    map_id = int(map_id)
    current = state._maps.get_curr_map()
    if int(current.id) == map_id:
        raise RuntimeError("不能删当前地图，先切到别的图再删")
    state._maps.remove_map(map_id)
    _maps_cache["at"] = 0.0
    _maps_cache["value"] = None
    _png_cache.pop(map_id, None)
    _trace("remove_map id=%s" % map_id)
    return _map_list()


def _switch(map_id):
    state._maps.switch_map(int(map_id))
    return _map_name(state._maps.get_curr_map())


def _points(info):
    names = _point_names(info.id)
    # 显示和去点用同一套解释（_stored_xy），不能各画各的，否则点位和图会镜像。
    points = []
    for guide in info.guide_pts:
        px, py, yaw = _stored_xy(info.id, guide)
        points.append(
            {
                "id": guide.id,
                "type": guide.type,
                "name": names.get(int(guide.id)) or _label(guide),
                "x": px,
                "y": py,
                "yaw": yaw,
            }
        )
    return points


def _map_detail(map_id):
    _map_png(map_id)
    info = state._maps.get_map(map_id)
    grid = info.grid_map
    return {
        "id": info.id,
        "name": info.name,
        "status": info.status,
        "width": grid.width,
        "height": grid.height,
        "resolution": grid.resolution,
        "origin_x": grid.origin.position.x,
        "origin_y": grid.origin.position.y,
        "level": 0.0,
        "points": _points(info),
    }


def _map_points_view(map_id):
    """只读站点，不生成底图。

    GET /maps/{id} 查历史图时用：`_map_detail` 会顺便编一张整图 PNG，
    历史图动辄上亿格，查一次站点没必要付这个代价。

    注意：GDK 第一次 `get_map(id)` 拿到的对象 guide_pts 还是空的（图只被
    拉了个壳）。这时补一次 `_map_png` 把整张图取下来再读，否则历史图的
    站点会一直是空表（现场：201 上有 6 个点，这里读出 0 个）。
    """
    info = state._maps.get_map(int(map_id))
    if not list(getattr(info, "guide_pts", []) or []):
        _map_png(int(map_id))
        info = state._maps.get_map(int(map_id))
    return {
        "id": int(info.id),
        # 别用 _map_name：那是对 get_all_map() 条目写的，这里 get_map() 的
        # MapInfo 没有 is_curr_map，历史图会直接抛 AttributeError。
        "name": str(getattr(info, "name", "") or ""),
        "points": _points(info),
    }


def _map_png(map_id):
    cached = _png_cache.get(map_id)
    info = state._maps.get_map(map_id)
    grid = info.grid_map
    stamp = (grid.width, grid.height, len(grid.data), 20)
    width, height = grid.width, grid.height
    data = grid.data
    if cached and cached[0] == stamp:
        return cached[1]
    rows = _png_rows(width, height, data, COLORS, UNKNOWN, False)
    png = _png_encode(width, height, rows, 6)
    _png_cache[map_id] = (stamp, png)
    return png


# ---------------------------------------------------------------- 实时栅格预览
def _on_grid(proto, _info):
    try:
        png = _occupancy_png(proto)
        info = proto.info
        meta = {
            "ok": True,
            "width": int(info.width),
            "height": int(info.height),
            "resolution": float(info.resolution),
            "origin_x": float(info.origin.position.x),
            "origin_y": float(info.origin.position.y),
            "frame": "same",
        }
    except Exception as exc:
        print("live grid: %s" % exc, flush=True)
        return
    with _live_lock:
        _live["png"] = png
        _live["meta"] = meta
        _live["at"] = time.time()


def _file_live():
    """实时栅格文件兜底：3 秒内写过才用（订阅没数据时）。"""
    info_path = config.GRID_INFO
    if not os.path.isfile(config.GRID_COLOR_PNG) or time.time() - os.path.getmtime(config.GRID_COLOR_PNG) >= config.LIVE_TTL:
        return None, None
    blob = open(config.GRID_COLOR_PNG, "rb").read()
    width, height = _png_size(blob)
    parts = open(info_path).read().split()
    cells = float(parts[0])
    if cells <= 0:
        raise RuntimeError("栅格分辨率无效")
    res = 1.0 / cells
    meta = {
        "ok": True,
        "width": width,
        "height": height,
        "resolution": res,
        "origin_x": -float(parts[1]) * res,
        "origin_y": -float(parts[2]) * res,
        "level": 0.0,
    }
    return blob, meta


def _live_png():
    with _live_lock:
        png, at = _live["png"], _live["at"]
    if png and time.time() - at < config.LIVE_TTL:
        return png
    try:
        blob, _meta = _file_live()
    except (OSError, RuntimeError, IndexError, ValueError):
        return None
    return blob


def _live_meta():
    with _live_lock:
        meta, at = _live.get("meta"), _live["at"]
    if meta and at and time.time() - at < config.LIVE_TTL:
        return meta
    try:
        _blob, meta = _file_live()
    except (OSError, RuntimeError, IndexError, ValueError):
        return {"ok": False}
    return meta or {"ok": False}


def live_png():
    return _live_png()


def live_meta():
    return _live_meta()


def current_map():
    return _map_name(state._maps.get_curr_map())
