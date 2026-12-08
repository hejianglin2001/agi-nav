"""重定位（地图上对位置）与点云预览。

重定位请求要发栅格下标，不是米：平板确认时的 x/y 是地图系米，
底盘按 (下标 - 原点格) * 分辨率 再算一次，直接发米会差二十多米。
"""
import time

from .. import config

from ..base import state
from .frames import _reset_curr_live, _reset_odom_bridge, _schedule_cal
from ..base.geometry import _cell_xy
from ..base.state import _cloud, _drive, _reloc
from ..base.trace import _trace

# 点云分辨率的短缓存（/api/state 每 80ms 轮询，不能每次都问 GDK）
_cloud_res_cache = {"at": 0.0, "v": 0.0}

# 厂家不回包：多久后按置信度判定成功、多久判失败（工作台轮询 result，必须有终态）
# 0.5s：定位置信度在重定位成功后 1~2 帧内就起来了，以前等 1.5 秒再推断，
# 加上 view 缓存和工作台 1Hz 轮询，点击确认要 3 秒以上才有反馈。
_RELOC_INFER_SEC = 0.5
_RELOC_GIVEUP_SEC = 25.0


def _on_loc_rsp(proto, _info):
    uid = proto.uuid
    if isinstance(uid, bytes):
        uid = uid.decode()
    uid = str(uid or "")
    if uid:
        _reloc["uuid"] = uid
    elif not _reloc["uuid"]:
        _reloc["uuid"] = "rsp"
    _reloc["result"] = int(proto.result)
    _reloc["reason"] = str(proto.reason or "")
    _reloc["at"] = time.time()
    if int(proto.result) != 1:
        # 这条如果是「开机续定位」发的，说明车已经不在上次那个位置了：
        # 基线作废，交给人手动点，机器不再自己重试。
        if str(state._hd_resume.get("uuid") or "") == uid:
            from .frames import drop_map_pose
            drop_map_pose("开机续定位失败，基线已作废")
            state._hd_resume["note"] = "开机续定位失败，请手动重定位"
    if int(proto.result) == 1:
        _drive["on"] = False
        _reset_odom_bridge()
        # 不要在这里清 _last_good / _keep：回包时定位往往还没收敛，置信度仍是 0，
        # 清了就会掉到"里程计取逆"那套近似坐标上，图标顺着 odom 一路飘出图外。
        _schedule_cal("reloc", 1.5, 0.0)
    _trace("reloc rsp result=%s uuid=%s reason=%s" % (_reloc["result"], _reloc["uuid"], _reloc["reason"]))
    print("loc rsp", _reloc["result"], _reloc["uuid"], _reloc["reason"], flush=True)


def _map_cell_xy(x, y, map_id):
    grid = state._maps.get_map(int(map_id)).grid_map
    return _cell_xy(x, y, grid)


def _relocalize(x, y, yaw, has_pose, map_id=None):
    import genie_msgs_pb.msg.GlobalLocalRequest_pb2 as global_loc

    if state._loc_pub is None:
        raise RuntimeError("定位请求没有就绪")
    # 工作台有时把 /navigation/maps 里的快照编号(UUID)带过来，底盘只认数字图号；
    # 原样丢给 int() 会抛异常、确认直接 500。认不出来就当"当前图"。
    if map_id is not None:
        try:
            map_id = int(map_id)
        except (TypeError, ValueError):
            map_id = None
    if map_id is None:
        map_id = state._maps.get_curr_map().id
    elif int(state._maps.get_curr_map().id) != int(map_id):
        state._maps.switch_map(int(map_id))
    req = global_loc.GlobalLocalRequest()
    req.control = 1
    req.uuid = str(time.time_ns())
    cell_x = cell_y = 0.0
    mx = my = 0.0
    if has_pose:
        # 草稿统一是地图系米制（网页已不做取反），这里只换算成栅格下标。
        mx, my = float(x), float(y)
        cell_x, cell_y = _map_cell_xy(mx, my, map_id)
        req.relocalization_mode = 1
        req.x = cell_x
        req.y = cell_y
        req.theta = float(yaw)
    else:
        req.relocalization_mode = 2
    _reloc["uuid"] = req.uuid
    _reloc["result"] = None
    _reloc["reason"] = ""
    _reloc["at"] = 0.0
    _reloc["sent"] = time.time()
    state._loc_pub.publish(req)
    _trace("reloc send meters=%.3f,%.3f cells=%.3f,%.3f yaw=%.3f mode=%s uuid=%s" % (
        mx, my, cell_x, cell_y,
        float(yaw if has_pose else 0), req.relocalization_mode, req.uuid))
    return {"ok": True, "mode": int(req.relocalization_mode), "uuid": req.uuid}


def _reloc_state():
    """重定位的当前状态，给网页和工作台轮询。

    厂家不回包：`/slam/global_loc_response` 在本版 GDK 上我们一次都没收到过
    （整个日志 0 条 `reloc rsp`），所以 `result` 永远停在 null。工作台按这个字段
    判断，就会把"其实已经定上了"当成"重定位没反应"。
    这里在没回包时按**定位是否真的收敛**推断一次，让调用方能拿到终态：
    置信度上来算成功，久等不来自动判失败，别让人无限等。
    """
    if not _reloc["uuid"]:
        return {"ok": False}
    out = {
        "ok": True,
        "uuid": _reloc["uuid"],
        "result": _reloc["result"],
        "reason": _reloc["reason"],
    }
    if _reloc["result"] is None:
        sent = float(_reloc.get("sent") or 0.0)
        age = time.time() - sent if sent else 0.0
        if sent and age >= _RELOC_INFER_SEC and _reloc_confident():
            out["result"] = 1
            out["reason"] = "已定上（厂家没回包，按定位置信度判断）"
            out["inferred"] = True
        elif sent and age >= _RELOC_GIVEUP_SEC:
            out["result"] = -1
            out["reason"] = "%.0f 秒内没定上，重新扫描点云后再确认一次" % age
            out["inferred"] = True
        else:
            out["pending"] = True
    return out


def _reloc_confident():
    try:
        from .frames import loc
        snap = loc() or {}
        return bool(snap.get("ok")) and int(snap.get("confidence") or 0) >= config.LOC_CONF_MIN
    except Exception:
        return False


def reloc_state():
    return _reloc_state()


def await_reloc(uuid, timeout=8):
    deadline = time.time() + float(timeout)
    while time.time() < deadline:
        snap = _reloc_state()
        if snap.get("uuid") == uuid and snap.get("result") is not None:
            return snap
        time.sleep(0.2)
    return {"ok": True, "pending": True, "uuid": uuid}


# ---------------------------------------------------------------- 点云预览
def _on_cloud(proto, _info):
    try:
        # 先抽稀再转 tuple：一帧 2500+ 点，10Hz 下每帧全转一遍纯属白烧 CPU
        # （这个进程和厂家的 quark_navigation 共用 1-2 核，见 config/navigation.json
        # 的 cpu 项）。反正最后也只留 1500 个，早抽晚抽结果一样。
        raw = list(proto.points)
        step = max(1, len(raw) // 1500) if len(raw) > 1500 else 1
        points = [(float(p.x), float(p.y)) for p in raw[::step]]
    except Exception as exc:
        _trace("cloud bad %s" % exc)
        return
    # 栅格尺寸在 channels 里（实测 width/height = 800x800）。
    # 这是把下标换算成 base_link 米的关键：原点在下标正中，不是质心。
    try:
        gw = gh = 0.0
        for ch in proto.channels:
            if ch.name == "width" and len(ch.values):
                gw = float(ch.values[0])
            elif ch.name == "height" and len(ch.values):
                gh = float(ch.values[0])
        if gw > 0 and gh > 0:
            state._cloud_grid.update(w=gw, h=gh, at=time.time())
    except Exception as exc:
        _trace("cloud channels bad %s" % exc)
    # 抽稀已经在上面转 tuple 之前做过了，这里不要再切一次。
    _cloud["points"] = points
    _cloud["at"] = time.time()
    now = time.time()
    if now - _cloud.get("log", 0) > 2:
        _cloud["log"] = now
        _trace("cloud points=%d" % len(points))


def _cloud_body(live):
    # live=True 走在 /navigation/view 的请求线程上，不能问 GDK。分辨率用上次的，没有就用默认。
    if live:
        res = _cloud_res_cache["v"] or float(config.GRID_RES_DEFAULT)
    else:
        res = _cloud_res()
    return {"ok": True, "points": _cloud["points"], "source": "map",
            "grid_w": state._cloud_grid["w"], "grid_h": state._cloud_grid["h"],
            "res": res}


def _cloud_state(live=False):
    # 高精度模式的重定位也用「点云跟墙重合」这套，点云来自 tagloc 的
    # /hd_slam/2D_cloud：下标是 tagloc 本地栅格（800x800，原点在正中），
    # 所以要带上栅格尺寸和分辨率，前端才能换算成地图坐标。
    if state._nav_mode["precision"]:
        snap = state._hd_cloud
        if not snap["points"] or time.time() - snap["at"] > 2:
            return {"ok": False, "points": []}
        grid = state._hd_cloud_grid
        res = 0.05
        info = state._hd_map["value"]
        if info is not None:
            try:
                res = float(info.map_info.grid_map.info.resolution)
            except Exception:
                pass
        return {"ok": True, "points": snap["points"], "source": "hd",
                "grid_w": grid["w"], "grid_h": grid["h"], "res": res}
    fresh = bool(_cloud["points"]) and time.time() - _cloud["at"] <= 2
    if not fresh:
        # 重定位会把厂家的 /slam/2D_cloud 打断（见 base/state._cloud_on）。我们请求过
        # 预览就补发一次 start——2 秒最多一次，别把厂家那条请求队列刷爆。
        now = time.time()
        if state._cloud_on and now - float(_cloud.get("kick") or 0.0) > 2:
            _cloud["kick"] = now
            try:
                _cloud_pub_cmd("start")
                _trace("cloud kick: 流断了，补发 start")
            except Exception as exc:
                _trace("cloud kick failed: %s" % exc)
        # 预览还开着就把上一帧留着。Pad / 8877 能拖，是因为流没断；工作台 1 秒才问一次，
        # 这里一清空，人还没拖完点就没了。
        if state._cloud_on and _cloud["points"]:
            return _cloud_body(live)
        return {"ok": False, "points": []}
    # 普通点云同协议：base_link + 本地栅格下标，原点在正中。
    # 分辨率用当前地图的（实测两者都是 0.05），带 1 秒缓存，别每 80ms 问一次 GDK。
    return _cloud_body(live)


def _cloud_res():
    now = time.time()
    if now - _cloud_res_cache["at"] < 1.0 and _cloud_res_cache["v"]:
        return _cloud_res_cache["v"]
    value = float(config.GRID_RES_DEFAULT)
    try:
        # get_curr_map() 给的是 MapName（只有 id/name），没有 grid_map；
        # 之前这里一直抛异常被吞掉，等于永远用默认分辨率。要用 get_map 换完整信息。
        cur = state._maps.get_curr_map()
        grid = state._maps.get_map(int(cur.id)).grid_map.info
        value = float(grid.resolution) or value
    except Exception:
        pass
    _cloud_res_cache.update(at=now, v=value)
    return value


def _cloud_pub_cmd(action):
    import genie_msgs_pb.msg.CommonRequest_pb2 as common_req

    if state._cloud_pub is None:
        raise RuntimeError("预览点云没有就绪")
    req = common_req.CommonRequest()
    req.data = 1 if action == "start" else 0
    req.uuid = str(time.time_ns())
    state._cloud_pub.publish(req)
    # 记下意图：stop 是用户/建图明确不要预览，断流时就不许偷偷补发。
    state._cloud_on = action == "start"
    return {"ok": True, "action": action}


def cloud_state(live=False):
    return _cloud_state(live)
