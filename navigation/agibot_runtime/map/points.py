"""导航点：库里的点位坐标系、读取换算、写回地图库。

点位只允许一套坐标：地图系米制（和 get_curr_pose / 底图 / 规划同系）。
  page = 新版直接存地图系（原值直出）
  odom = 旧版把 /slam/odom 原值写进去了，读出来要取逆一次

换算只有 `_stored_xy` 一个出口，显示 / 打点 / 去点都走它。
"""
import json
import math
import os
import sqlite3
import time

import hmi_msgs_pb.hmi_map_pb2 as hmi_map

from .. import config

from ..base import state
from ..pose.frames import _apply_cal
from ..base.geometry import _quat_yaw
from ..base.state import _grid_cache, _point_frames
from ..base.trace import _trace


def _load_point_frames():
    try:
        data = json.load(open(config.POINTS_FRAME_FILE))
    except (OSError, ValueError, TypeError):
        return
    if isinstance(data, dict):
        _point_frames.update({str(k): str(v) for k, v in data.items()})


def _save_point_frames():
    try:
        with open(config.POINTS_FRAME_FILE, "w") as handle:
            json.dump(_point_frames, handle)
    except OSError:
        pass


def _mark_point_frame(map_id, point_id, frame):
    _point_frames["%s:%s" % (int(map_id), int(point_id))] = str(frame)
    _save_point_frames()


def _point_frame_mark(map_id, point_id):
    return _point_frames.get("%s:%s" % (int(map_id), int(point_id)))


# ---------------------------------------------------------------- 栅格空闲度
def invalidate_grid_cache(map_id=None):
    """栅格缓存作废。

    保存/切图/删图之后必须调：缓存 TTL 是 20 秒，比这期间写进去的新栅格还旧，
    工作台保存完读到的还是上一张图（现场感受就是"保存后地图半天才变"）。
    map_id 给了就只作废这张，否则整块清掉。
    """
    try:
        key = None if map_id is None else int(map_id)
    except (TypeError, ValueError):
        key = None
    if key is not None and _grid_cache.get("key") != key:
        return
    _grid_cache.update(key=None, at=0.0, grid=None)


def _grid_of(map_id):
    """缓存栅格，用来判断点位落在空闲区（0 空闲 / 100 障碍 / 255 未知）。"""
    now = time.time()
    key = int(map_id)
    if _grid_cache["grid"] is not None and _grid_cache["key"] == key and now - _grid_cache["at"] < config.GRID_CACHE_TTL:
        return _grid_cache["grid"]
    try:
        grid = state._maps.get_map(key).grid_map
        value = {
            "w": int(grid.width),
            "h": int(grid.height),
            "res": float(grid.resolution),
            "ox": float(grid.origin.position.x),
            "oy": float(grid.origin.position.y),
            "data": list(grid.data),
        }
    except Exception as exc:
        _trace("grid read fail map=%s err=%s" % (map_id, exc))
        value = None
    _grid_cache.update(key=key, at=now, grid=value)
    return value


def _free_score(map_id, x, y):
    """2=空闲，1=未知，0=障碍/越界。"""
    g = _grid_of(map_id)
    if not g or not g["data"] or g["res"] <= 0:
        return 1
    cx = int((float(x) - g["ox"]) / g["res"])
    cy = int((float(y) - g["oy"]) / g["res"])
    if cx < 0 or cy < 0 or cx >= g["w"] or cy >= g["h"]:
        return 0
    value = g["data"][cy * g["w"] + cx]
    if value == 0:
        return 2
    if value >= 50:
        return 0
    return 1


def _clearance(map_id, x, y, radius=None):
    """到最近障碍格的距离（米）。用来判断这个点车身放不放得下。

    车身是 0.77 × 0.59m（footprint 半长 0.386、半宽 0.293），外接半径约 0.48m。
    贴墙打点（实测 0.43m）车就会卡在那里：路径能算出来，但局部控制器所有采样
    轨迹都判碰撞，报 `No valid control sequence`。所以打点时就得提醒。
    """
    g = _grid_of(map_id)
    if not g or not g["data"] or g["res"] <= 0:
        return None
    res = float(g["res"])
    reach = float(radius if radius is not None else config.POINT_CLEAR_SCAN)
    best = None
    i0 = max(0, int((float(x) - reach - g["ox"]) / res))
    i1 = min(g["w"], int((float(x) + reach - g["ox"]) / res) + 1)
    j0 = max(0, int((float(y) - reach - g["oy"]) / res))
    j1 = min(g["h"], int((float(y) + reach - g["oy"]) / res) + 1)
    data = g["data"]
    for j in range(j0, j1):
        base = j * g["w"]
        for i in range(i0, i1):
            if data[base + i] >= 50:
                d = math.hypot((i + 0.5) * res + g["ox"] - float(x),
                               (j + 0.5) * res + g["oy"] - float(y))
                if best is None or d < best:
                    best = d
    return best


def _segment_clear(map_id, x0, y0, x1, y1, need=None, step=0.05):
    """直线段上每个采样点的最低空位。用来判断"自己开过去"安不安全。

    补位本来只检查目标点，但车是从当前位置直线挪过去的，中途贴墙一样会蹭。
    静态地图是已知的，整段都留出 need 以上的空位才允许自己开。
    """
    need = config.MICRO_CLEAR_MIN if need is None else float(need)
    dist = math.hypot(float(x1) - float(x0), float(y1) - float(y0))
    samples = max(2, int(dist / step) + 1)
    # 扫描半径略大于 need：比它更空的采样点一律当作"够用"，
    # 这样整段都很空时返回的是 need 附近的值，而不是 None（None 会让日志看不出所以然）。
    worst = need
    for k in range(samples + 1):
        t = k / float(samples)
        x = float(x0) + t * (float(x1) - float(x0))
        y = float(y0) + t * (float(y1) - float(y0))
        clear = _clearance(map_id, x, y, need + 0.2)
        if clear is None:
            continue
        if clear < worst:
            worst = clear
        if clear < need:
            return clear        # 已经不够了，不用再扫
    return worst


# ---------------------------------------------------------------- 坐标换算
def _stored_xy(map_id, guide):
    """库里点位 → 地图系 (x, y, yaw)。显示、打点、去点共用这一处换算。

    page 点就是地图系米制，原值直出。
    odom 点是旧版把 /slam/odom 原值直接写进去的，而 odom 是地图系的逆变换，
    所以读出来要取逆一次（frames._apply_cal）。
    """
    x = float(guide.pt.position.x)
    y = float(guide.pt.position.y)
    yaw = _quat_yaw(guide.pt.orientation)
    if _point_frame(map_id, guide) != "odom":
        return x, y, yaw
    mx, my, myaw = _apply_cal(x, y, yaw)
    return mx, my, myaw


def _point_frame(map_id, guide):
    """这个点入库时用的是哪套坐标。

    有打点标记就信标记；没有标记时看哪种解释落在空闲区：
    - 只有一种落在空地 → 那种（原值闲=page，翻过去才闲=odom）
    - 两种都落在空地/都未知 → 分不出来，按 page。新程序写点只写 page
      （`_add_point` 就是 page），猜成 odom 会静默把目标镜像到原点另一侧，
      187 的点 2 就这么偏了 1m —— 宁可原值不动，也别翻。
    """
    mark = _point_frame_mark(map_id, guide.id)
    if mark in ("page", "odom"):
        return mark
    x = float(guide.pt.position.x)
    y = float(guide.pt.position.y)
    fx, fy, _ = _apply_cal(x, y, _quat_yaw(guide.pt.orientation))
    raw_score = _free_score(map_id, x, y)
    flip_score = _free_score(map_id, fx, fy)
    if raw_score != flip_score:
        return "page" if raw_score > flip_score else "odom"
    _trace("point frame ambiguous map=%s point=%s raw/free=%s/%s 按 page" %
           (map_id, guide.id, raw_score, flip_score))
    return "page"


def _label(point):
    """底盘上的点名。name 空着时用 alias.chinese，厂家把显示名放在这个字段。"""
    text = str(getattr(point, "name", "") or "").strip()
    if text:
        return text
    alias = getattr(point, "alias", None)
    if alias is None:
        return ""
    return str(getattr(alias, "chinese", "") or "").strip()


def _stamp_name(point, name):
    point.name = name
    alias = getattr(point, "alias", None)
    if alias is not None and hasattr(alias, "chinese"):
        alias.chinese = name


# ---------------------------------------------------------------- 地图库
def _stored_update(map_id):
    msg = hmi_map.UpdateMapInfo()
    con = sqlite3.connect(config.MAP_DB_URI, uri=True)
    try:
        row = con.execute("SELECT updated_map_info FROM maps WHERE id=?", (int(map_id),)).fetchone()
    finally:
        con.close()
    if row and row[0]:
        msg.ParseFromString(row[0])
    if not msg.guide_pts:
        info = state._maps.get_map(int(map_id))
        for guide in info.guide_pts:
            point = msg.guide_pts.add()
            point.id = int(guide.id)
            point.type = int(guide.type)
            # 名字也要带上：整张覆盖写回时，漏掉就别把别人起好的点名抹了。
            _stamp_name(point, _label(guide))
            point.pt.pose.position.x = guide.pt.position.x
            point.pt.pose.position.y = guide.pt.position.y
            point.pt.pose.position.z = guide.pt.position.z
            point.pt.pose.orientation.x = guide.pt.orientation.x
            point.pt.pose.orientation.y = guide.pt.orientation.y
            point.pt.pose.orientation.z = guide.pt.orientation.z
            point.pt.pose.orientation.w = guide.pt.orientation.w
    # 库里这份 updated_map_info 经常没有 name。底盘 get_map 的 guide.name 才是系统里的名字，
    # 空着不补，下一次整表写回会把名字抹掉，页面就只剩「点位几」。
    if msg.guide_pts and any(not point.name for point in msg.guide_pts):
        try:
            info = state._maps.get_map(int(map_id))
            live = {int(g.id): _label(g) for g in info.guide_pts}
        except Exception:
            live = {}
        for point in msg.guide_pts:
            if not _label(point):
                text = live.get(int(point.id), "")
                if text:
                    _stamp_name(point, text)
    # 这次改名之前已经记住的名字也要写进同一条消息。整张覆盖只带当前这一个名字时，
    # 底盘会把其余点存成空名，pad 地图管理里就显示 unname。
    for point in msg.guide_pts:
        if _label(point):
            continue
        saved = _point_names_local.get("%s:%s" % (int(map_id), int(point.id)))
        if saved:
            _stamp_name(point, saved)
    msg.id = int(map_id)
    return msg


def _point_names(map_id):
    names = {}
    try:
        msg = _stored_update(map_id)
        names = {int(point.id): _label(point) for point in msg.guide_pts if _label(point)}
    except Exception:
        pass
    prefix = "%s:" % int(map_id)
    for key, name in _point_names_local.items():
        if not key.startswith(prefix) or not name:
            continue
        pid = key[len(prefix):]
        if pid.isdigit() and not names.get(int(pid)):
            names[int(pid)] = name
    return names


def _add_point(map_id, x, y, yaw, name, point_type, frame="page"):
    if int(point_type) != 0:
        raise RuntimeError("充电点的 type 端侧没有定义，这次只能写导航点")
    name = str(name).strip()
    if not name:
        raise RuntimeError("先填写导航点名称")
    if state._map_pub is None:
        raise RuntimeError("地图写入没有就绪")
    msg = _stored_update(map_id)
    point = msg.guide_pts.add()
    point.id = (max(item.id for item in msg.guide_pts[:-1]) + 1) if len(msg.guide_pts) > 1 else 1
    point.type = 0
    _stamp_name(point, name)
    # 规划 / get_curr_pose 与网页画面坐标同系。入库直接存这套，不要再翻成 /slam/odom（会镜像）。
    mx, my = float(x), float(y)
    point.pt.header.frame_id = "map"
    point.pt.pose.position.x = mx
    point.pt.pose.position.y = my
    point.pt.pose.orientation.z = math.sin(float(yaw) / 2.0)
    point.pt.pose.orientation.w = math.cos(float(yaw) / 2.0)
    state._map_pub.publish(msg)
    _remember_name(map_id, point.id, name)
    _mark_point_frame(map_id, point.id, "page")
    clear = _clearance(map_id, mx, my)
    _trace("add_point frame=%s map=%.3f,%.3f yaw=%.3f name=%s clear=%s"
           % (frame, mx, my, float(yaw), name, None if clear is None else round(clear, 2)))
    out = {"id": point.id, "name": name, "type": 0, "x": mx, "y": my,
           "clearance": None if clear is None else round(clear, 2)}
    if clear is not None and clear < config.POINT_CLEAR_MIN:
        out["warn"] = ("这个点离障碍只有 %.0fcm，车身 0.77×0.59m 放不下，"
                       "导航会报「算不出轨迹」。离墙 60cm 以上再打" % (clear * 100))
    return out


def _update_point_poses(map_id, rows):
    """按点位 id 改坐标，不增不删、不切图。整张覆盖写回底盘（GDK UpdateMapInfo）。

    rows: [{"id": 2, "x": 0.391, "y": 0.492, "yaw": 1.4818}]，坐标是**地图系**
    （和 /state、/maps、网页画的是同一套）。这就是智元的「保存地图」：
    底盘数据库才是权威，写进去之后导航、重定位、网页读到的都是新坐标。
    """
    if state._map_pub is None:
        raise RuntimeError("地图写入没有就绪")
    msg = _stored_update(map_id)
    by_id = {int(gp.id): gp for gp in msg.guide_pts}
    changed = []
    for row in rows or []:
        pid = int(row["id"])
        gp = by_id.get(pid)
        if gp is None:
            raise RuntimeError("这张图上没有点 %s（可能刚被别人删过）" % pid)
        yaw = float(row["yaw"])
        gp.pt.header.frame_id = "map"
        gp.pt.pose.position.x = float(row["x"])
        gp.pt.pose.position.y = float(row["y"])
        gp.pt.pose.orientation.z = math.sin(yaw / 2.0)
        gp.pt.pose.orientation.w = math.cos(yaw / 2.0)
        changed.append(pid)
    if not changed:
        raise RuntimeError("没有要改的点")
    state._map_pub.publish(msg)
    for pid in changed:
        _mark_point_frame(map_id, pid, "page")
    _trace("update_point_poses map=%s ids=%s xy=%s"
           % (map_id, changed, [(round(float(r["x"]), 3), round(float(r["y"]), 3)) for r in rows]))
    return {"ok": True, "map_id": int(map_id), "updated": changed}


def _edit_point(map_id, point_id, name=None, yaw=None):
    """改已有点的名字和朝向，坐标不动。整张覆盖写回，和 pad 改点同一条通道。"""
    if name is None and yaw is None:
        raise RuntimeError("没有要改的内容")
    if state._map_pub is None:
        raise RuntimeError("地图写入没有就绪")
    want = int(point_id)
    if name is not None:
        name = str(name).strip()
        if not name:
            raise RuntimeError("点位名称不能为空")
        _remember_name(map_id, want, name)
    msg = _stored_update(map_id)
    gp = next((item for item in msg.guide_pts if int(item.id) == want), None)
    if gp is None:
        if name is not None:
            _forget_name(map_id, want)
        raise RuntimeError("这张图上没有点 %s（可能刚被别人删过）" % want)
    if name is not None:
        _stamp_name(gp, name)
    if yaw is not None:
        # 页面上的角度是地图系。odom 旧点库存的是取反后的角，写回要再反一次。
        store = -float(yaw) if _point_frame_mark(map_id, want) == "odom" else float(yaw)
        gp.pt.pose.orientation.x = 0.0
        gp.pt.pose.orientation.y = 0.0
        gp.pt.pose.orientation.z = math.sin(store / 2.0)
        gp.pt.pose.orientation.w = math.cos(store / 2.0)
    state._map_pub.publish(msg)
    _trace("edit_point map=%s id=%s name=%s yaw=%s" % (map_id, want, gp.name, yaw))
    return {"ok": True, "id": want, "name": str(gp.name or ""), "map_id": int(map_id)}


def _remove_point(map_id, point_id):
    """删掉普通地图上的一个引导点。

    /map/update_map_req 的 UpdateMapInfo 是整张覆盖语义：把剩下的点重新发一遍，
    要删的那个不带，就等于删掉了（Pad 上删点也是这个效果）。
    """
    if state._map_pub is None:
        raise RuntimeError("地图写入没有就绪")
    want = int(point_id)
    msg = _stored_update(map_id)
    keep = [gp for gp in msg.guide_pts if int(gp.id) != want]
    if len(keep) == len(msg.guide_pts):
        raise RuntimeError("这张图上没有点 %s（可能刚被别人删过了）" % want)
    out = hmi_map.UpdateMapInfo()
    out.id = int(msg.id)
    for gp in keep:
        point = out.guide_pts.add()
        point.CopyFrom(gp)
    state._map_pub.publish(out)
    _forget_name(map_id, want)
    _point_frames.pop("%s:%s" % (int(map_id), want), None)
    _save_point_frames()
    _trace("remove_point map=%s id=%s 剩 %d 个" % (map_id, want, len(keep)))
    return {"ok": True, "id": want, "map_id": int(msg.id), "left": len(keep)}


def _names_path():
    return os.path.join(os.path.dirname(config.POINTS_FRAME_FILE), "point_names.json")


_point_names_local = {}


def _load_point_names():
    try:
        data = json.load(open(_names_path()))
    except (OSError, ValueError, TypeError):
        return
    if isinstance(data, dict):
        _point_names_local.update({str(k): str(v) for k, v in data.items() if v})


def _save_point_names():
    path = _names_path()
    try:
        os.makedirs(os.path.dirname(path), exist_ok=True)
        json.dump(_point_names_local, open(path, "w"), ensure_ascii=False)
    except OSError as exc:
        _trace("point names save fail err=%s" % exc)


def _remember_name(map_id, point_id, name):
    _point_names_local["%s:%s" % (int(map_id), int(point_id))] = str(name)
    _save_point_names()


def _forget_name(map_id, point_id):
    _point_names_local.pop("%s:%s" % (int(map_id), int(point_id)), None)
    _save_point_names()


_load_point_frames()
_load_point_names()
