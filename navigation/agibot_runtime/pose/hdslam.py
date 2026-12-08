"""高精度（HD）那套：地图、引导点、实时点云。

HD 由 tagloc 进程管，话题都在 /hd_slam、/hd_map 下，跟普通的 Map/Slam 接口
没有交集。好在一次 /hd_slam/get_map_req 就能同时拿到栅格和引导点，所以不用
再逐点调 query_guide_point_hd（那个会占着锁等 10 秒）。

约定：hd_map_info() 要等回包，只能在**已经持有 state._lock** 的地方调；
/api/state 全程只读内存，靠后台 hd_loop 定时刷。
"""
import glob
import json
import math
import os
import re
import threading
import time

from .. import config

from ..base import state
from ..base.geometry import _quat_yaw
from ..base.pngcodec import COLORS, UNKNOWN, _png_encode, _png_rows
from ..base.trace import _trace

# 点云只是给人看的背景，抽稀到这么多就够了，再多只是拖慢轮询。
HD_CLOUD_MAX = 1500

# tagloc 的状态机只写在它自己的日志里（/hd_slam/state 只是心跳，result 恒 0），
# 而位姿有没有返回完全不代表在不在建图：实测建图模式下 get_curr_pose_hd 有时
# 连续成功、有时连续失败。所以要判断"平板那头在干什么"，只能读这行日志。
# 新固件把当日日志丢到 boot*/ 下，根目录那份可能是几天前的，两边都扫取最新。
TAGLOG_GLOBS = (
    "/data/logs/tagloc_state_machine.log.INFO.*",
    "/data/logs/boot*/tagloc_state_machine.log.INFO.*",
)
TAGLOG_TAIL_BYTES = 200000
MODE_RE = re.compile(r"StateMachine In (.+?) Mode")
# 录点成功的地面真相（DDS 回包升级后经常丢，见 _hd_record_req）。
RECORD_MARK_RE = re.compile(rb"Record Type: data: 2|Get TargetPointRecord")
RECORD_COUNT_RE = re.compile(rb"record_count: (\d+)")
# tagloc 合并失败时把原因写在 Merge Faild 前一行（中文，UTF-8）。
MERGE_FAIL_RE = re.compile(rb"Merge Faild|Merge Failed")
MERGE_REASON_RE = re.compile("录制的反光条组个数[^\\n]*".encode())
# 定位到底成没成，只有 tagloc 日志这几行说得准：
#   「TagLoc Initialier Failed」         → 初始化失败，定位没成
#   「TagLoc Algorithm Is Running」      → 开始跟踪（只打一次，之后不再打）
#   「TagLoc High Loc Initialier Successed」→ 看着像成功，其实是假的：
#                                          每条 Failed 后 1 秒就打一条，紧接着又 Failed
# 实测失败循环每 15~16 秒刷一条 Failed，失败期间日志不会有别的结论。
# 所以判「定上了」只能靠「最后一条 Failed 距今 > FAIL_IDLE_SECONDS」。
# 注意 /hd_slam/global_loc_response 的 result=1 只是「请求已接受」，别拿它当成功。
# 用字节正则：日志按字节读、不解码（标记都是纯 ASCII），省一次 1MB 解码。
RELOC_MARK_RE = re.compile(
    rb"[IWEF]\d{4} (\d{2}):(\d{2}):(\d{2})\.\d+\s+\d+ [^\n]*TagLoc (Initialier Failed|Algorithm Is Running)")
# 最后一条 Failed 超过这么多秒没再出现，就认为失败循环已停 = 定上了。
# 取 20（实测循环周期 15~16 秒，留 1.2 倍余量）：太小会在失败循环里误判成功，
# 太大则点完重定位要干等很久才显示「定位有效」。
FAIL_IDLE_SECONDS = 20.0
# 日志扫描结果的缓存时长。轮询每秒都会问一次，这个缓存把磁盘读+正则的开销
# 摊到最多每 3 秒一次。3 秒远小于 FAIL_IDLE_SECONDS，不影响判据的准确性。
MARKS_TTL = 3.0
# 启动续定位的等待窗口：开机后定位服务/tagloc 要几十秒才就绪，这段时间里
# 发不出去就重试（只是等栈起来，不是替人重定位）。超过它就交给人手动点。
#
# 300s 而不是 120s：这个窗口是**从 nav 进程启动**开始算的，但 nav 常常比底盘
# 平台早起——实测 11:35 那次 nav 11:35:01 起、底盘 app ~11:35:40 才起（早 39s），
# 13:00 那次底盘 13:00:28 起、到 13:02:30 才定位好（≤122s）。两个一叠加就超过
# 120s，会出现"底盘刚醒我们已经放弃了"。
RESUME_WINDOW = 300.0
# 请求发出去后等定位收敛的时间。超了还没定上就明确告诉人手动点，
# 不再当"已经续上了"（以前只看请求发没发出去，odom 没起来时会一直假成功）。
RESUME_CONFIRM = 40.0
# 窗口内最多发几次。底盘刚上电时前几次请求会被直接丢掉（odom 还没起来），
# 只发一次就等于赌那一次恰好踩中点；300s / 40s ≈ 7，取 6 次留点余量。
RESUME_MAX_TRIES = 6
_marks_cache = {"at": 0.0, "value": None}

# ---------------------------------------------------------------- 回包
def _on_hd_map(proto, _info):
    state._hd_map.update(at=time.time(), value=proto)
    _sync_points(proto)


def _on_hd_maps(proto, _info):
    """HD 地图列表。普通地图列表走 Map.get_all_map()，HD 是另一个库（dlb 的
    hd_maps 表），两边完全独立，所以必须单拉一份。"""
    maps = []
    try:
        for item in proto.maps:
            maps.append({
                "id": int(item.id),
                "name": str(item.name or ""),
                "current": bool(item.is_curr_map),
            })
    except Exception as exc:
        _trace("hd maps bad %s" % exc)
        return
    state._hd_maps.update(at=time.time(), value=maps)


def _fill_loc_rsp(proto):
    rsp = state._hd_loc_rsp
    rsp["at"] = time.time()
    try:
        res = proto.result
        rsp["result"] = int(res.result)
        rsp["code"] = int(res.error_code)
        rsp["state"] = int(res.state)
        rsp["message"] = str(res.message)
    except Exception as exc:
        _trace("hd loc rsp bad %s" % exc)


def _on_hd_loc_start_rsp(proto, _info):
    _fill_loc_rsp(proto)


def _on_hd_loc_stop_rsp(proto, _info):
    _fill_loc_rsp(proto)


def _on_hd_state(proto, _info):
    """tagloc 心跳。它 IMU 掉帧会直接 Shutting Down，靠这个把建图状态收回来。"""
    state._hd_alive["at"] = time.time()


def _on_hd_mapping_rsp(proto, _info):
    state._hd_mapping_rsp["result"] = int(proto.result)
    state._hd_mapping_rsp["reason"] = str(proto.reason)
    state._hd_mapping_rsp["at"] = time.time()


def _on_hd_record_rsp(proto, _info):
    state._hd_record_rsp["result"] = int(proto.result)
    state._hd_record_rsp["reason"] = str(proto.reason)
    state._hd_record_rsp["at"] = time.time()


def _on_hd_loc_rsp(proto, _info):
    uid = proto.uuid
    if isinstance(uid, bytes):
        uid = uid.decode()
    uid = str(uid or "")
    # 只认我们自己发出去的那一条的应答。tagloc 重启前后、或者平板自己发的重定位，
    # 应答都会落到这个 topic 上；拿别人的 result=1 当「我定上了」就会误报有效。
    pending = str(state._hd_reloc.get("uuid") or "")
    if uid and pending and uid != pending:
        _trace("hd reloc rsp 忽略：uuid %s 不是我发的 %s" % (uid, pending))
        return
    if uid:
        state._hd_reloc["uuid"] = uid
    elif not state._hd_reloc["uuid"]:
        state._hd_reloc["uuid"] = "rsp"
    state._hd_reloc["result"] = int(proto.result)
    state._hd_reloc["reason"] = str(proto.reason or "")
    state._hd_reloc["at"] = time.time()
    _trace("hd reloc rsp result=%s reason=%s" % (state._hd_reloc["result"], state._hd_reloc["reason"]))
    # result=1 只代表「请求已接受」——实测接下来 tagloc 会记 Successed 然后
    # 5 秒后打 Initialier Failed!!!，根本没定上。所以这里不置成功标记，
    # 交给 hd_localized() 读日志判定。只把「有没有成功过」的判定提前一点：
    # 如果这条是明确的失败应答，立刻清掉，别等那 1 秒缓存。
    if int(proto.result) != 1:
        state._hd_localized.update(ok=False, at=0.0)
        # 开机续定位用的是「上次定成功时存的位姿」当初始猜测。它一旦失败，
        # 说明车已经不在那个位置了（实测差 0.59m，tagloc 直接判
        # 「Pose diff exceeded」），这个基线就永久作废。
        # 不做重试：现场要求是「续不上就让人来点一次」，机器不自己反复猜。
        # 删掉基线之后界面会显示「无基线」，明确告诉人：这次必须手动重定位。
        if str(state._hd_resume.get("uuid") or "") == uid:
            state._hd_resume["note"] = "开机续定位失败，请手动重定位"
            _drop_baseline("开机续定位失败，基线已作废")
        return
    # 成功了也先按「还没确认」处理，让日志判据接管；稍后存位姿时会再校验一次。
    # 注意这里不能动 since：since 是「这次重定位请求发出的时刻」，跟着应答往后推
    # 会把紧接着出现的 Algorithm Is Running 判成「旧标记」。
    state._hd_localized.update(at=0.0)
    threading.Timer(4.0, _remember_pose).start()


def _drop_baseline(reason):
    """把重启基线删掉。基线只在「车还停在原地」时有用，一旦重定位失败就作废。"""
    try:
        os.remove(config.HD_LAST_POSE_FILE)
        _trace("baseline dropped: %s" % reason)
    except OSError:
        pass


def _remember_pose():
    """把当前高精度位姿存盘（只存成功的、且属于当前这张图的）。"""
    pose = state._hd_pose
    info = state._hd_map["value"]
    if not hd_localized():
        # 没真正定上就别存：tagloc 这时也会回一个原点附近的位姿（现场存下来是
        # -0.00,-0.00），下次拿它当初始猜测必然匹配失败，反而是个坑。
        return
    if not pose.get("ok") or info is None:
        return
    if time.time() - float(pose.get("at") or 0) > 5.0:
        return
    try:
        with open(config.HD_LAST_POSE_FILE, "w") as handle:
            json.dump({
                "map_id": int(info.id),
                "x": float(pose["x"]), "y": float(pose["y"]), "yaw": float(pose["yaw"]),
            }, handle)
    except (OSError, TypeError, ValueError) as exc:
        _trace("hd remember pose %s" % exc)


def _load_last_pose():
    try:
        with open(config.HD_LAST_POSE_FILE) as handle:
            data = json.load(handle)
        return float(data["x"]), float(data["y"]), float(data.get("yaw") or 0.0), int(data["map_id"])
    except (OSError, ValueError, TypeError, KeyError):
        return None


def _sync_points(info):
    """引导点顺手灌进 _hd_points：去点那边就靠这份缓存，不用再单独扫。"""
    pts = []
    try:
        for gp in info.guide_pts:
            pos, ori = gp.pt.pose.position, gp.pt.pose.orientation
            pts.append({
                "id": int(gp.id),
                # 平板和我方打点都会写 name，界面上直接显示名字比显示 id 好认。
                "name": str(getattr(gp, "name", "") or ""),
                "x": float(pos.x), "y": float(pos.y), "z": float(pos.z),
                "yaw": _quat_yaw(ori),
                "qx": float(ori.x), "qy": float(ori.y),
                "qz": float(ori.z), "qw": float(ori.w),
            })
    except Exception as exc:
        _trace("hd points bad %s" % exc)
        return
    state._hd_points.update(at=time.time(), value=pts)


def _on_hd_cloud(proto, _info):
    try:
        points = [(float(p.x), float(p.y)) for p in proto.points]
        # header 写的是 base_link，坐标是 tagloc 本地栅格的下标（整数）。
        # width/height 两个 channel 给出栅格尺寸（实测 800x800），原点在下标正中：
        #   base_link 下 = (下标 - 尺寸/2) * 地图分辨率
        # 2026-10-29 标定验证：按这个换算 + 当前位姿画到图上，和墙的重合率 40%~47%，
        # 只剩 0.15m 平移量；而按「点云质心挂在落点上」画就会整体偏掉。
        gw = gh = 0.0
        for ch in proto.channels:
            if ch.name == "width" and len(ch.values):
                gw = float(ch.values[0])
            elif ch.name == "height" and len(ch.values):
                gh = float(ch.values[0])
        state._hd_cloud_grid.update(w=gw, h=gh, at=time.time())
    except Exception as exc:
        _trace("hd cloud bad %s" % exc)
        return
    if len(points) > HD_CLOUD_MAX:
        points = points[:: max(1, len(points) // HD_CLOUD_MAX)]
    state._hd_cloud.update(points=points, at=time.time())


# ---------------------------------------------------------------- 请求
def hd_maps_info(max_age=10.0):
    """问一次 HD 地图列表。调用方必须已经持有 state._lock。"""
    now = time.time()
    if state._hd_maps["value"] is not None and now - state._hd_maps["at"] < max_age:
        return state._hd_maps["value"]
    pub = state._hd_maps_pub
    if pub is None:
        return state._hd_maps["value"]
    import genie_msgs_pb.msg.CommonRequest_pb2 as common_req

    req = common_req.CommonRequest()
    req.uuid = str(time.time_ns())
    try:
        pub.publish(req)
    except Exception as exc:
        _trace("hd maps req %s" % exc)
        return state._hd_maps["value"]
    deadline = time.time() + 1.0
    while time.time() < deadline:
        if state._hd_maps["at"] > now:
            break
        time.sleep(0.03)
    return state._hd_maps["value"]


def hd_map_info(max_age=3.0):
    """问一次 HD 地图（栅格 + 引导点）。调用方必须已经持有 state._lock。"""
    now = time.time()
    cached = state._hd_map["value"]
    if cached is not None and now - state._hd_map["at"] < max_age:
        return cached
    pub = state._hd_map_pub
    if pub is None:
        return cached
    import genie_msgs_pb.msg.CommonRequest_pb2 as common_req

    req = common_req.CommonRequest()
    req.uuid = str(time.time_ns())
    try:
        pub.publish(req)
    except Exception as exc:
        _trace("hd map req %s" % exc)
        return cached
    deadline = time.time() + 1.5
    while time.time() < deadline:
        if state._hd_map["at"] > now:
            break
        time.sleep(0.03)
    return state._hd_map["value"]


def hd_maps_state():
    """HD 地图列表，纯内存。切换 HD 地图的请求类型没探明（CommonRequest /
    HmiMap 发过去都不生效），所以这里只给列表，切换还是在平板上做。"""
    maps = state._hd_maps["value"]
    return {
        "ok": maps is not None,
        "maps": maps or [],
        "at": round(state._hd_maps["at"], 1),
    }


def hd_relocalize(x, y, yaw=0.0, has_pose=True):
    """HD 重定位。实测结论（2026-10-29 现场验证通过）：

    - 话题 /hd_slam/global_loc_request，类型就是普通的 GlobalLocalRequest
    - x/y 必须是**栅格下标**，不是米（实测传米会落到地图左上角）
    - control=1，relocalization_mode=1；theta 只是初始猜测，匹配会自己收敛
    """
    import genie_msgs_pb.msg.GlobalLocalRequest_pb2 as gl

    if state._hd_loc_pub is None:
        raise RuntimeError("高精度重定位没有就绪")
    info = state._hd_map["value"]
    if info is None:
        hd_map_info(max_age=0.0)
        info = state._hd_map["value"]
    if info is None:
        raise RuntimeError("还没读到高精度地图，没法重定位")
    grid = info.map_info.grid_map
    res = float(grid.info.resolution)
    ox = float(grid.info.origin.position.x)
    oy = float(grid.info.origin.position.y)
    req = gl.GlobalLocalRequest()
    req.control = 1
    req.uuid = str(time.time_ns())
    if has_pose:
        req.relocalization_mode = 1
        req.x = (float(x) - ox) / res
        req.y = (float(y) - oy) / res
        req.theta = float(yaw)
    else:
        req.relocalization_mode = 2
    state._hd_reloc.update(uuid=req.uuid, result=None, reason="", at=0.0)
    # 从这次请求发出的时刻起，日志里再出现的「Algorithm Is Running」才算这次的成果。
    state._hd_localized.update(ok=False, at=0.0, since=time.time())
    state._hd_loc_pub.publish(req)
    _trace("hd reloc meters=%.3f,%.3f -> cells=%.2f,%.2f yaw=%.3f mode=%s"
           % (float(x), float(y), req.x, req.y, req.theta, req.relocalization_mode))
    return {"ok": True, "mode": int(req.relocalization_mode), "uuid": req.uuid}


def hd_reloc_state():
    if not state._hd_reloc["uuid"]:
        return {"ok": False}
    return {
        "ok": True,
        "uuid": state._hd_reloc["uuid"],
        "result": state._hd_reloc["result"],
        "reason": state._hd_reloc["reason"],
    }


def _tagloc_mode(max_age=2.0):
    """tagloc 当前状态机模式（Mapping / Global Loc / Cancel …），读它自己的日志。

    为什么不用位姿判断：实测建图模式下 get_curr_pose_hd 有时连续成功有时连续失败，
    靠它猜会在「刚点建图」时把会话撤掉（现场：点建图没反应）。日志这行才是权威。
    """
    now = time.time()
    cached = state._hd_mode
    if cached.get("at") and now - cached["at"] < max_age:
        return cached.get("value") or ""
    value = ""
    try:
        path = _newest_taglog()
        if path:
            size = os.path.getsize(path)
            with open(path, "rb") as handle:
                if size > TAGLOG_TAIL_BYTES:
                    handle.seek(size - TAGLOG_TAIL_BYTES)
                    handle.readline()      # 丢掉被截断的半行
                text = handle.read().decode("utf-8", "replace")
            found = MODE_RE.findall(text)
            if found:
                value = found[-1]
    except Exception as exc:
        _trace("hd mode read %s" % exc)
    state._hd_mode.update(at=now, value=value)
    return value


def _taglog_merge_error(path, size_before):
    """合并请求之后的新日志。失败返回 tagloc 原话，否则 None。"""
    if not path:
        return None
    try:
        size = os.path.getsize(path)
        if size <= size_before:
            return None
        with open(path, "rb") as handle:
            handle.seek(size_before)
            chunk = handle.read()
    except OSError as exc:
        _trace("hd merge log read %s" % exc)
        return None
    if not MERGE_FAIL_RE.search(chunk):
        return None
    reason = MERGE_REASON_RE.search(chunk)
    if reason:
        return reason.group(0).decode("utf-8", "replace")
    return "tagloc 合并失败（Merge Faild），新图没写进去"


def _newest_taglog():
    files = []
    for pattern in TAGLOG_GLOBS:
        files.extend(glob.glob(pattern))
    return max(files, key=os.path.getmtime) if files else None


def _taglog_saw_record(path, size_before):
    """path 从 size_before 起的新字节里，有没有这次录点的痕迹。"""
    try:
        size = os.path.getsize(path)
        if size <= size_before:
            return False
        with open(path, "rb") as handle:
            handle.seek(size_before)
            chunk = handle.read()
        if not RECORD_MARK_RE.search(chunk):
            return False
        counts = [int(x) for x in RECORD_COUNT_RE.findall(chunk)]
        # Record Type 先到，count 随后往上爬；看到 ≥1 才算真录上，避免只接到请求头。
        return bool(counts) and max(counts) >= 1
    except Exception as exc:
        _trace("hd record log read %s" % exc)
        return False


def hd_cloud(action):
    """开/关高精度点云预览（重定位时看，建图时绝对不能开，见 hd_mapping）。"""
    if state._hd_cloud_pub is None:
        raise RuntimeError("高精度点云预览没有就绪")
    import genie_msgs_pb.msg.CommonRequest_pb2 as common_req

    req = common_req.CommonRequest()
    req.data = 1 if action == "start" else 0
    req.uuid = str(time.time_ns())
    state._hd_cloud_pub.publish(req)
    state._hd_cloud_on = (action == "start")
    return {"ok": True, "action": action}


def _cloud_off():
    """静默关点云：建图前必做，失败也不能挡住建图。"""
    if not state._hd_cloud_on:
        return
    try:
        hd_cloud("stop")
    except Exception as exc:
        _trace("hd cloud off %s" % exc)


def _hd_mapping_req(data, wait=2.0):
    """发 /hd_slam/mapping_request，等 /hd_slam/mapping_response。"""
    if state._hd_mapping_pub is None:
        raise RuntimeError("高精度建图没有就绪")
    import genie_msgs_pb.msg.CommonRequest_pb2 as common_req

    req = common_req.CommonRequest()
    req.uuid = str(time.time_ns())
    req.data = int(data)
    prev = state._hd_mapping_rsp["at"]
    state._hd_mapping_pub.publish(req)
    deadline = time.time() + wait
    while time.time() < deadline:
        if state._hd_mapping_rsp["at"] > prev:
            break
        time.sleep(0.03)
    result = state._hd_mapping_rsp["result"]
    reason = state._hd_mapping_rsp["reason"]
    if state._hd_mapping_rsp["at"] <= prev:
        raise RuntimeError(_tagloc_dead_hint())
    if result is not None and int(result) != 1:
        raise RuntimeError(reason or ("建图请求失败: result=%s" % result))
    return True


def hd_cloud_png(size=240):
    """建图中的实时点云预览，返回 PNG 字节或 None。

    点云数值是 tagloc 的栅格下标（header 写的是 base_link，别信），建图会话
    的 origin 我们拿不到，所以按点云自己的包围盒铺满整张画布：看不到绝对
    坐标，但能看出墙的轮廓在长，比平板建图时一片空白强。
    """
    pts = state._hd_cloud["points"]
    if not pts:
        return None
    now = time.time()
    cache = state._hd_cloud_png
    if cache["v"] and now - cache["at"] < 0.4 and cache["n"] == len(pts):
        return cache["v"]
    xs = [p[0] for p in pts]
    ys = [p[1] for p in pts]
    lo_x, hi_x = min(xs), max(xs)
    lo_y, hi_y = min(ys), max(ys)
    span = max(hi_x - lo_x, hi_y - lo_y, 1.0)
    pad = span * 0.08
    scale = (size - 2) / (span + 2 * pad)
    bg = bytes((248, 246, 241))
    fg = bytes((36, 48, 42))
    buf = bytearray(bg * (size * size))
    for x, y in pts:
        px = int((x - lo_x + pad) * scale)
        py = int((y - lo_y + pad) * scale)
        if 0 <= px < size and 0 <= py < size:
            i = (py * size + px) * 3
            buf[i : i + 3] = fg
    rows = [b"\x00" + bytes(buf[y * size * 3 : (y + 1) * size * 3]) for y in range(size - 1, -1, -1)]
    blob = _png_encode(size, size, rows, 1)
    cache.update(v=blob, at=now, n=len(pts))
    return blob


def _tagloc_dead_hint():
    return ("tagloc 没回话，它多半又崩了（IMU 掉帧会自杀）。等 15 秒左右它自己重启，"
            "再点一次；这次的操作不算数")


def _hd_record_req(data=2, wait=3.0):
    """发 /slam/record_spec_loc_req 录高精度点（data=2）。

    优先等 DDS 回包；回包经常丢（固件升级后空 payload / 共享内存挤爆），
    那就看 tagloc 自己的日志——它写了 Record Type + record_count≥1 才算真录上。
    两者都没有才报失败，避免再把「其实录上了」误报成没回话。
    """
    if state._hd_rec_pub is None:
        raise RuntimeError("高精度录点没有就绪")
    import genie_msgs_pb.msg.CommonRequest_pb2 as common_req

    req = common_req.CommonRequest()
    req.uuid = str(time.time_ns())
    req.data = int(data)
    path = _newest_taglog()
    try:
        size_before = os.path.getsize(path) if path else 0
    except OSError:
        path, size_before = None, 0
    prev = state._hd_record_rsp["at"]
    state._hd_rec_pub.publish(req)
    deadline = time.time() + wait
    saw_log = False
    while time.time() < deadline:
        if state._hd_record_rsp["at"] > prev:
            break
        if path and _taglog_saw_record(path, size_before):
            saw_log = True
            break
        time.sleep(0.05)
    if state._hd_record_rsp["at"] > prev:
        result = state._hd_record_rsp["result"]
        if result is not None and int(result) != 1:
            raise RuntimeError(state._hd_record_rsp["reason"] or ("录点失败: result=%s" % result))
        return True
    if saw_log or (path and _taglog_saw_record(path, size_before)):
        _trace("hd record: DDS 没回包，tagloc 日志确认已录")
        return True
    raise RuntimeError("录点：" + _tagloc_dead_hint())


def hd_mapping(action):
    """高精度建图。2026-10-29 现场从 tagloc 日志反推出来的 data 语义：

    - data=1 开始建图   → 「StateMachine In Mapping Mode」
    - data=2 录制高精度点 → 「Record Type: data: 2」，走 /slam/record_spec_loc_req
    - data=3 合并保存   → 「StateMachine In Map Merge Mode」，写出 merged_map.pcd
    - data=0 取消       → 「StateMachine In Cancel Mode」，不发布地图

    必须录过点才能保存（tagloc 里「Target Point Is Empty」会直接不让存）。
    """
    st = state._hd_mapping
    if action == "start":
        # 建图前必须先关点云。2026-10-29 做了对照实验（都在机器人上跑）：
        #   建图 + 不开点云 → 60 秒不崩、进程 pid 不变；
        #   建图 + 开点云   → 几十秒内 source_checker 报
        #                     「IMU has received no data for 2 consecutive check cycles」
        #                     然后 Shutting Down!!!，那次建图全丢。
        # 原因是 tagloc 建图时一边攒 fused_cloud（实测两万多点）一边算 2D 点云，
        # 把它自己的 IMU 回调线程饿死了。平板建图时什么都不显示，正是同一个道理。
        _cloud_off()
        _hd_mapping_req(1)
        st.update(active=True, points=0, note="建图中", probe=0.0, started_at=time.time())
        # 必须立刻把模式缓存写成 Mapping。_tagloc_mode 有 2 秒缓存，里面还留着
        # 点建图之前的 "Global Loc"/"Cancel"，后台 _refresh_once 会读到它、
        # 判定「tagloc 已经退出建图」并把 active 清掉 —— 界面就是一闪又回来，
        # 非得再点第二下（现场日志：17:44:24 follow tagloc: 模式=Global Loc，建图状态清掉）。
        state._hd_mode.update(at=time.time(), value="Mapping")
        # 建图会覆盖当前图，建完必须重新重定位，定位标记先清掉。
        state._hd_localized.update(ok=False, at=0.0, since=time.time())
        return {"ok": True, "action": "start", "note": st["note"],
                "hint": "建图中不显示点云（显示会让 tagloc 掉线），走完一圈点「录高精度点」再保存"}
    if action == "record":
        if not st["active"]:
            raise RuntimeError("还没开始建图，先点开始建图")
        _hd_record_req()
        st["points"] += 1
        st["note"] = "已录 %d 个高精度点" % st["points"]
        return {"ok": True, "action": "record", "points": st["points"], "note": st["note"]}
    if action == "save":
        if not st["active"]:
            raise RuntimeError("还没开始建图")
        if st["points"] <= 0:
            raise RuntimeError("还没录高精度点，先录一个点再保存")
        before = _current_hd_id()
        # 合并是重计算，tagloc 那颗 IMU 线程很容易被饿死（source_checker 掉帧
        # 超过 80ms 两次就直接 Shutting Down，会话全丢）。先把实时点云停了再合并。
        try:
            hd_cloud("stop")
            time.sleep(0.4)
        except Exception as exc:
            _trace("hd cloud stop %s" % exc)
        path = _newest_taglog()
        try:
            size_before = os.path.getsize(path) if path else 0
        except OSError:
            path, size_before = None, 0
        # 合并要算点云，tagloc 那边 1~2 秒，等久一点。
        # DDS 回包的 result=1 只表示请求被接住，合并失败也这样回。
        _hd_mapping_req(3, wait=8.0)
        st.update(active=False, probe=0.0, started_at=0.0)
        reason = _taglog_merge_error(path, size_before)
        if reason:
            st["note"] = reason
            raise RuntimeError(reason)
        # 合并完的图要重新问：不清这几个缓存，界面会一直显示上一张图的点和尺寸。
        _drop_hd_cache()
        after = _current_hd_id(force=True)
        if after == before:
            st["note"] = "tagloc 说合并完了，但库里没多出新图"
            raise RuntimeError("保存没成功：tagloc 回了成功，可新图没写进库。"
                               "多半是合并时它自己崩了，重新建一次")
        st["note"] = "已保存为图 %s" % after
        return {"ok": True, "action": "save", "map_id": after, "note": st["note"]}
    if action in ("cancel", "stop"):
        _hd_mapping_req(0)
        st.update(active=False, points=0, note="已取消", probe=0.0, started_at=0.0)
        return {"ok": True, "action": "cancel", "note": st["note"]}
    raise RuntimeError("不认识的建图动作: %s" % action)


def _current_hd_id(force=False):
    """当前高精度图 id。保存前后各读一次，用来判断到底有没有存下新图。"""
    if force:
        _drop_hd_cache()
    maps = hd_maps_info(max_age=0.0 if force else 2.0) or []
    for m in maps:
        if m.get("current"):
            return m.get("id")
    return None


def _drop_hd_cache():
    """把 HD 图和点的缓存全部作废，逼下一次重新问 tagloc。"""
    state._hd_map["at"] = 0.0
    state._hd_maps["at"] = 0.0
    state._hd_points["at"] = 0.0
    # 图换了，旧图的位姿就是错的（现场踩过：保存完新图，车标还停在上一张图的坐标上）。
    state._hd_pose.update(ok=False, at=time.time())
    # 换图必然要重新重定位，别把「上一张图定上了」当成这一张也定上了。
    # at 置 0 让 hd_localized() 下一次立刻重读日志，别被 1 秒缓存挡住。
    state._hd_localized.update(ok=False, at=0.0, since=time.time())
    # 新会话（tagloc 重启 / 切图）之后位姿一定丢了，必须由人点一次重定位。
    # 这里只是把「还在等续定位」的标记放下，不再发任何请求。


def _hd_loc_task(start=True, wait=6.0):
    """起/停高精度定位（tagloc 的 TagLoc）。

    2026-10-29 实测：发 HighPrecisionLocalizationStartRequest 后 tagloc 打
    「Get LocStartReq Topic」→「Start Tag Loc」。**没有初值时它会
    「TagLoc Initialier Failed」**——它要靠地图里的高精度点当基准。
    所以正常流程是：先起定位，再在图上点个大概位置（reloc_hd 带初值）。
    """
    pub = state._hd_loc_task_pub if start else state._hd_loc_stop_pub
    if pub is None:
        raise RuntimeError("高精度定位启动没有就绪")
    import pnc_msgs_pb.pnc_service_pb2 as pnc

    rsp = state._hd_loc_rsp
    prev = rsp["at"]
    req = pnc.HighPrecisionLocalizationStartRequest() if start else pnc.HighPrecisionLocalizationStopRequest()
    req.request_id = time.time_ns()
    rsp["request_id"] = req.request_id
    try:
        pub.publish(req)
    except Exception as exc:
        raise RuntimeError("高精度定位请求没发出去: %s" % exc)
    deadline = time.time() + wait
    while time.time() < deadline:
        if rsp["at"] > prev:
            break
        time.sleep(0.05)
    if rsp["at"] <= prev:
        raise RuntimeError("高精度定位请求没回执，tagloc 可能崩了，等它重启再试")
    return {
        "ok": True,
        "started": bool(start),
        "result": rsp["result"],
        "code": rsp["code"],
        "state": rsp["state"],
        "message": rsp["message"],
    }


def hd_loc_start():
    return _hd_loc_task(True)


def hd_loc_stop():
    # 停定位就等于放弃当前位置，界面必须回到「需要重定位」。
    state._hd_localized.update(ok=False, at=0.0, since=time.time())
    return _hd_loc_task(False)


def hd_mapping_state():
    st = state._hd_mapping
    alive = time.time() - state._hd_alive["at"] < 5
    if st["active"] and not alive:
        # tagloc 重启了，建图会话跟着没了，别让界面还挂着"建图中"。
        st.update(active=False, points=0, note="tagloc 掉线了（IMU 掉帧会自杀），这次建图作废，得重新开始")
    return {
        "ok": True,
        "active": st["active"],
        "points": st["points"],
        "note": st["note"],
        "can_save": st["active"] and st["points"] > 0,
        "alive": alive,
    }


# ---------------------------------------------------------------- 对外状态
def hd_add_point(x, y, yaw=0.0, name=""):
    """往当前高精度图里加一个导航点（跟普通模式一样：在图上点一下、起个名）。

    端侧写通道是 /hd_map/update_map_req（hmi_msgs.UpdateMapInfo）。
    现场验证：发这条之后平板上立刻能看到新点，说明落库的是它；
    /hd_slam/set_map_req 虽然 tagloc 订阅着，但点写不进去。

    消息内容是「整张图的点」而不是增量，所以要把已有的点全部带回去再追加，
    只发新点会把老点冲掉。

    写完之后 tagloc 不是同步更新的，得自己轮询重拉，否则界面上看不到刚打的点
    （实测延迟 1~10 秒不定）。
    """
    name = str(name).strip()
    if not name:
        raise RuntimeError("先填写点位名称")
    if state._hd_map_upd_pub is None:
        raise RuntimeError("高精度图写入没有就绪")
    info = state._hd_map["value"]
    if info is None:
        hd_map_info(max_age=0.0)
        info = state._hd_map["value"]
    if info is None:
        raise RuntimeError("还没读到高精度地图")
    import hmi_msgs_pb.hmi_map_pb2 as hmi_map

    msg = hmi_map.UpdateMapInfo()
    msg.id = int(info.id)
    for gp in info.guide_pts:
        point = msg.guide_pts.add()
        point.id = int(gp.id)
        point.type = int(gp.type)
        point.name = str(gp.name or "")
        point.pt.header.frame_id = str(gp.pt.header.frame_id or "map")
        point.pt.pose.position.x = float(gp.pt.pose.position.x)
        point.pt.pose.position.y = float(gp.pt.pose.position.y)
        point.pt.pose.position.z = float(gp.pt.pose.position.z)
        point.pt.pose.orientation.x = float(gp.pt.pose.orientation.x)
        point.pt.pose.orientation.y = float(gp.pt.pose.orientation.y)
        point.pt.pose.orientation.z = float(gp.pt.pose.orientation.z)
        point.pt.pose.orientation.w = float(gp.pt.pose.orientation.w)
    next_id = max([int(gp.id) for gp in info.guide_pts], default=0) + 1
    point = msg.guide_pts.add()
    point.id = next_id
    point.type = 2          # 高精度图上的点都用 2，和 tagloc 自己录的一致
    point.name = name
    point.pt.header.frame_id = "map"
    point.pt.pose.position.x = float(x)
    point.pt.pose.position.y = float(y)
    point.pt.pose.position.z = 0.0
    point.pt.pose.orientation.z = math.sin(float(yaw) / 2.0)
    point.pt.pose.orientation.w = math.cos(float(yaw) / 2.0)
    state._hd_map_upd_pub.publish(msg)
    _trace("hd_add_point map=%s id=%s x=%.3f y=%.3f yaw=%.3f name=%s"
           % (int(info.id), next_id, float(x), float(y), float(yaw), name))
    # 等 tagloc 把新点吐回来（不定，实测 1~10 秒），最多等 6 秒别把请求拖死。
    deadline = time.time() + 6.0
    landed = False
    while time.time() < deadline:
        time.sleep(0.6)
        hd_map_info(max_age=0.0)
        cur = state._hd_map["value"]
        if cur is not None and any(int(gp.id) == next_id for gp in cur.guide_pts):
            landed = True
            break
    return {"ok": True, "id": next_id, "name": name, "x": float(x), "y": float(y),
            "map_id": int(info.id), "landed": landed}


def hd_remove_point(point_id):
    """删掉高精度图上的一个点。

    端侧没有「删点」的单独接口，UpdateMapInfo 是整张覆盖的语义，
    所以做法是：把当前所有点读出来，去掉要删的那个，再整张发回去。
    这和 Pad 上删点的效果一样，只是我们替它算好剩下的集合。
    """
    if state._hd_map_upd_pub is None:
        raise RuntimeError("高精度图写入没有就绪")
    info = state._hd_map["value"]
    if info is None:
        hd_map_info(max_age=0.0)
        info = state._hd_map["value"]
    if info is None:
        raise RuntimeError("还没读到高精度地图")
    want = int(point_id)
    keep = [gp for gp in info.guide_pts if int(gp.id) != want]
    if len(keep) == len(info.guide_pts):
        raise RuntimeError("图上没有点 %s（可能刚被别人删过了）" % want)
    import hmi_msgs_pb.hmi_map_pb2 as hmi_map

    msg = hmi_map.UpdateMapInfo()
    msg.id = int(info.id)
    for gp in keep:
        point = msg.guide_pts.add()
        point.CopyFrom(gp)
    state._hd_map_upd_pub.publish(msg)
    _trace("hd_remove_point map=%s id=%s 剩 %d 个点"
           % (int(info.id), want, len(keep)))
    deadline = time.time() + 6.0
    gone = False
    while time.time() < deadline:
        time.sleep(0.6)
        hd_map_info(max_age=0.0)
        cur = state._hd_map["value"]
        if cur is not None and not any(int(gp.id) == want for gp in cur.guide_pts):
            gone = True
            break
    if not gone:
        raise RuntimeError("删点的请求发出去了，但 tagloc 那边还没生效，稍后再刷新看看")
    return {"ok": True, "id": want, "map_id": int(info.id), "left": len(keep)}


def hd_edit_point(point_id, name=None, yaw=None):
    """改高精度点的名字和朝向，坐标不动。整张覆盖发回 /hd_map/update_map_req。"""
    if name is None and yaw is None:
        raise RuntimeError("没有要改的内容")
    if state._hd_map_upd_pub is None:
        raise RuntimeError("高精度图写入没有就绪")
    info = state._hd_map["value"]
    if info is None:
        hd_map_info(max_age=0.0)
        info = state._hd_map["value"]
    if info is None:
        raise RuntimeError("还没读到高精度地图")
    want = int(point_id)
    if not any(int(gp.id) == want for gp in info.guide_pts):
        raise RuntimeError("图上没有点 %s（可能刚被别人删过了）" % want)
    if name is not None:
        name = str(name).strip()
        if not name:
            raise RuntimeError("点位名称不能为空")
    import hmi_msgs_pb.hmi_map_pb2 as hmi_map

    msg = hmi_map.UpdateMapInfo()
    msg.id = int(info.id)
    for gp in info.guide_pts:
        point = msg.guide_pts.add()
        point.CopyFrom(gp)
        if int(point.id) != want:
            continue
        if name is not None:
            point.name = name
        if yaw is not None:
            point.pt.pose.orientation.x = 0.0
            point.pt.pose.orientation.y = 0.0
            point.pt.pose.orientation.z = math.sin(float(yaw) / 2.0)
            point.pt.pose.orientation.w = math.cos(float(yaw) / 2.0)
    state._hd_map_upd_pub.publish(msg)
    _trace("hd_edit_point map=%s id=%s name=%s yaw=%s" % (int(info.id), want, name, yaw))
    deadline = time.time() + 6.0
    while time.time() < deadline:
        time.sleep(0.6)
        hd_map_info(max_age=0.0)
        cur = state._hd_map["value"]
        if cur is None:
            continue
        hit = next((gp for gp in cur.guide_pts if int(gp.id) == want), None)
        if hit is None:
            continue
        name_ok = name is None or str(hit.name or "") == name
        yaw_ok = yaw is None or abs(_wrap_angle(_quat_yaw(hit.pt.pose.orientation) - float(yaw))) < 0.05
        if name_ok and yaw_ok:
            return {"ok": True, "id": want, "name": str(hit.name or ""), "map_id": int(info.id)}
    raise RuntimeError("改点的请求发出去了，但 tagloc 那边还没生效，稍后再刷新看看")


def _wrap_angle(rad):
    return (rad + math.pi) % (2 * math.pi) - math.pi


# ---------------------------------------------------------------- 对外状态
def hd_map_state():
    """纯内存：/api/state 每次轮询都会调它，这里一次 GDK 都不碰。"""
    info = state._hd_map["value"]
    pose = dict(state._hd_pose)
    # 位姿只认最近 3 秒内的，且建图中 tagloc 没有定位。否则车标会停在上一张图的坐标上。
    if not pose.get("ok") or time.time() - float(pose.get("at") or 0) > 3.0:
        pose["ok"] = False
    if info is None:
        return {"ok": False, "pose": pose}
    grid = info.map_info.grid_map
    meta = grid.info
    points = []
    for gp in info.guide_pts:
        pos = gp.pt.pose.position
        points.append({
            "id": int(gp.id),
            "type": int(getattr(gp, "type", 2)),
            "name": str(getattr(gp, "name", "") or ""),
            "x": round(float(pos.x), 3),
            "y": round(float(pos.y), 3),
            "yaw": _quat_yaw(gp.pt.pose.orientation),
        })
    return {
        "ok": True,
        "id": int(info.id),
        "name": str(info.name or ""),
        "status": int(info.status),
        "width": int(meta.width),
        "height": int(meta.height),
        "resolution": float(meta.resolution),
        "origin_x": float(meta.origin.position.x),
        "origin_y": float(meta.origin.position.y),
        "points": points,
        "pose": pose,
        "reloc": hd_reloc_state(),
        # 现在到底定没定上，以 tagloc 日志为准（result=1 只是请求被接受）。
        "localized": hd_localized(),
        # 开机续定位的结果：整个进程只补一次，续不上就提示人手动点。
        # 界面拿 note 显示「为什么还没定上」，别让人以为机器在偷偷重试。
        "resume": {
            "done": bool(state._hd_resume["done"]),
            "note": str(state._hd_resume.get("note") or ""),
        },
        # 有没有重启基线（定上过一次才会存）。重启后靠它续定位，
        # 界面上也让用户一眼看出「这轮能不能自动续上」。
        # _load_last_pose() 返回的是 (x, y, yaw, map_id) 元组，没文件才是 None。
        "baseline": (lambda p: None if p is None else {"map_id": p[3]})(
            _load_last_pose()
        ),
    }


def hd_map_png():
    info = state._hd_map["value"]
    if info is None:
        raise RuntimeError("还没读到高精度地图")
    grid = info.map_info.grid_map
    meta = grid.info
    width, height = int(meta.width), int(meta.height)
    data = list(grid.data)
    if width <= 0 or height <= 0 or len(data) < width * height:
        raise RuntimeError("高精度栅格是空的")
    stamp = (int(info.id), width, height, len(data))
    cached = state._hd_png.get("v")
    if cached and cached[0] == stamp:
        return cached[1]
    # HD 栅格里 255 是"没观测到"（占绝大多数），照普通地图涂灰整张图就是一片灰。
    # 这里把它当空闲底色，只把 100 的障碍描出来，才看得出地图结构。
    data = [0 if v in (255, -1) else v for v in data]
    rows = _png_rows(width, height, data, COLORS, UNKNOWN, False)
    png = _png_encode(width, height, rows, 6)
    state._hd_png.update(v=(stamp, png))
    return png


# ---------------------------------------------------------------- 后台刷新
def hd_loop():
    """高精度模式下定时刷位姿和地图列表（地图本身只按需取）。"""
    from ..runtime import call

    # 启动后把定位续上（普通 / 高精度各走各的基线），整轮进程只做一次；
    # 之后不再自动重定位——模式互切、tagloc 重启都得由人手动点一次。
    while True:
        time.sleep(1.5)
        _watch_tagloc()
        if not state._nav_mode["precision"]:
            # 普通模式不刷高精度位姿，但「启动续定位」要在这里补上（只做一次）。
            try:
                _resume_localization()
            except Exception as exc:
                _trace("resume localize: %s" % exc)
            continue
        try:
            call(_refresh_once)
        except Exception as exc:
            _trace("hd loop: %s" % exc)


def _refresh_once():
    now = time.time()
    # 先读 tagloc 到底在哪一档（读日志，2 秒缓存）。这是唯一的权威依据：
    # 位姿能不能拿到完全不代表在不在建图。
    mode = _tagloc_mode()
    if mode == "Mapping" and state._hd_cloud_on:
        # 不管是平板点进建图、还是我们自己刚开了点云，只要 tagloc 在建图就必须关：
        # 建图 + 推点云 = 它 IMU 线程被饿死 → Shutting Down（做过对照实验，稳定复现）。
        _cloud_off()
        _trace("hd mapping: tagloc 进建图模式，点云主动关掉")
    if mode and mode != "Mapping" and state._hd_mapping["active"]:
        # 刚点建图的头几秒里，tagloc 的日志可能还没落到 "Mapping Mode"，
        # 读到旧模式就把会话撤掉的话，表现就是「点一下建图闪回来、要点第二下」。
        # 所以给一个宽限期：建图开始 6 秒内不因为模式不对而清状态。
        age = now - float(state._hd_mapping.get("started_at") or 0.0)
        if age > 6.0:
            # 平板那头已经退出建图（Cancel / Global Loc …），我们这边不能还挂着
            # 「录点/保存」，否则位姿永远不刷、导航还会报没有当前位姿。
            state._hd_mapping.update(active=False, points=0, note="", probe=0.0, started_at=0.0)
            _trace("hd mapping follow tagloc: 模式=%s，建图状态清掉" % mode)
    if state._hd_mapping["active"]:
        # 建图中 tagloc 不输出定位，每 1.5 秒去敲一次纯属给它加负载——它过载会被
        # 自己的 IMU 看门狗打死、整个建图会话报废。建图中降到每 3 秒问一次。
        if now - state._hd_mapping.get("probe", 0.0) < 3.0:
            state._hd_pose.update(ok=False, at=now)
            return
        state._hd_mapping["probe"] = now
    hd_maps_info(max_age=8.0)
    # 当前图变了就重拉一次栅格和点：保存了新图、或者在平板上切了图，
    # 不跟就会一直显示上一张图（现场踩过：图 6 都存好了，网页还挂图 3）。
    _follow_current_map()
    # 地图本身基本不变，只在切模式/手动刷新/保存后取（见 set_nav_mode /
    # scan_hd_points / hd_mapping）。每 1.5 秒问一次会让 tagloc 一直刷
    # "get_map_rsp uuid error"（实测 1188 条），所以这里只更新位姿。
    try:
        pose = state._slam.get_curr_pose_hd()
        state._hd_pose.update(
            ok=True,
            x=float(pose.position.x),
            y=float(pose.position.y),
            yaw=_quat_yaw(pose.orientation),
            at=now,
        )
    except Exception as exc:
        state._hd_pose.update(ok=False, at=now)
        _trace("hd pose: %s" % exc)
    # 位姿有了不代表定上了（tagloc 没定位时也回原点位姿），所以单独看定位标记，
    # 程序启动后一次性续定位。放最后：前面先把图和点刷好，续定位才有个准的目标。
    # 注意这不是「自动重定位」——只在启动时按上次存下来的位姿补一次，之后不再自己发。
    try:
        _resume_localization()
    except Exception as exc:
        _trace("resume localize: %s" % exc)


def _follow_current_map():
    """缓存的 HD 图不是当前图就重拉。当前图以 /hd_map/get_all_maps_rsp 为准。"""
    maps = state._hd_maps["value"] or []
    cur = None
    for m in maps:
        if m.get("current"):
            cur = m.get("id")
            break
    if cur is None:
        return
    info = state._hd_map["value"]
    if info is not None and int(info.id) == int(cur):
        return
    try:
        hd_map_info(max_age=0.0)
    except Exception as exc:
        _trace("hd follow map %s: %s" % (cur, exc))


def _watch_tagloc():
    """tagloc 心跳断了又回来，说明它中途自杀重启过，缓存全是上一个会话的。

    不清的话界面会一直显示重启前那张图的点和尺寸——现场就踩到过：
    平板上新图都存好了，网页还挂着旧图的三个点。
    """
    now = time.time()
    alive = now - state._hd_alive["at"] < 3.0
    beat = state._hd_beat
    # 只在「亲眼看到掉线，之后又看到活着」时才认定重启过。
    # 以前的条件是 now - beat["at"] > 5.0，而 beat["at"] 就是本函数自己上次跑的时间——
    # 主循环一卡（取位姿会阻塞），间隔超过 5 秒就误判成「tagloc 重启了」，
    # 于是每 7 秒清一次缓存和定位标记，界面永远显示「需要重定位」（现场就是这么卡的）。
    if not alive:
        beat["dead"] = True
    elif beat.get("dead"):
        beat["dead"] = False
        _drop_hd_cache()
        state._hd_pose.update(ok=False, at=now)
        # tagloc 自杀了，建图会话跟着没了；不清 active 的话界面会一直挂着
        # 「录点/保存」，还会挡住位姿刷新（现场就这么卡住的）。
        if state._hd_mapping["active"]:
            state._hd_mapping.update(active=False, points=0,
                                     note="tagloc 重启过，这次建图作废，得重新开始", probe=0.0)
        _trace("tagloc reconnected, hd cache dropped")
        # tagloc 一重启位姿就没了（它不持久化定位结果），机器人整机重启也是同一个道理。
        # 不在这里补重定位：位姿要不要续、续在哪，都由人确认（续定位只在程序启动时做一次）。
    beat.update(at=now, alive=alive)


def _tagloc_reloc_marks():
    """从 tagloc 日志尾部找最近一次「开始跟踪」和「初始化失败」各距今多少秒。

    返回 {"running": 秒 或 None, "failed": 秒 或 None}。
    日志时间戳是本地时间，和 time.localtime() 同一套，按当天的秒数折算。

    这个函数每秒都会被问到（轮询），而 tagloc 日志量大、1MB 一滚，全量读
    再 utf-8 解码 + 正则会实打实吃掉几十毫秒 CPU，还是在全局锁里。所以：
    1. 结果缓存 MARKS_TTL 秒，短时间内反复问不再碰磁盘；
    2. 全程按字节正则匹配，不解码（那些标记都是纯 ASCII）。
    """
    now = time.time()
    cached = _marks_cache["value"]
    if cached is not None and now - _marks_cache["at"] < MARKS_TTL:
        return dict(cached)
    out = {"running": None, "failed": None}
    try:
        path = _newest_taglog()
        if not path:
            return out
        size = os.path.getsize(path)

        def read_tail(limit):
            with open(path, "rb") as handle:
                if size > limit:
                    handle.seek(size - limit)
                    handle.readline()      # 丢掉被截断的半行
                return handle.read()

        found = RELOC_MARK_RE.findall(read_tail(TAGLOG_TAIL_BYTES))
        if not found:
            # 定位成功之后日志里就只剩每帧的处理记录，量很大，那条「Failed」
            # 很快会滚出尾部窗口。这时回退到读整个文件（最多 1MB），
            # 否则会把「早就定上了」误判成「没有证据 = 没定上」。
            found = RELOC_MARK_RE.findall(read_tail(size))
        last = {"running": None, "failed": None}
        for hh, mm, ss, kind in found:
            # 字节正则返回 bytes，统一成 str 再比。
            kind = kind.decode() if isinstance(kind, bytes) else kind
            key = "failed" if kind.startswith("Initialier") else "running"
            last[key] = int(hh) * 3600 + int(mm) * 60 + int(ss)
        now_lt = time.localtime()
        now_sod = now_lt.tm_hour * 3600 + now_lt.tm_min * 60 + now_lt.tm_sec
        for key, sod in last.items():
            if sod is None:
                continue
            age = (now_sod - sod) % 86400
            out[key] = float(age)
        _marks_cache.update(at=now, value=dict(out))
        return out
    except Exception as exc:
        _trace("tagloc reloc marks %s" % exc)
        return out


def hd_localized(max_age=1.0):
    """现在到底定没定上。纯读内存 + 最多每秒读一次日志。

    判据只有一条主线：**失败循环停了没有**。

    实测 tagloc 的失败循环是每 15~16 秒刷一条「TagLoc Initialier Failed!!!」，
    并且每条 Failed 后 1 秒还会打一条「High Loc Initialier Successed」——那条
    Successed 是假的，紧接着下一轮照样 Failed。所以真正可靠的信号是：
    最后一条 Failed 距今超过 20 秒（>1.2 倍循环周期），说明它不再重试了，
    也就是定上了。定上之后日志里只剩 「Precessing Frame / Robot Is Static」。

    为什么不再要求「见到 Algorithm Is Running」：定位成功后 tagloc 不再打印
    这个标记，而日志每 1MB 轮转、每帧几十行，那条标记很快滚出读取窗口。
    早先的写法要求「标记必须比 since 新」，等于要求它反复打印 Running——
    永远满足不了，于是刚操作完就判 False、过一会儿又 True，来回抖动。
    抖动会让界面误报「需要重定位」，重定位期间位姿短暂中断，用户点「去这里」就撞上
    「没有当前位姿」。整个链条的源头就是这一处判据。

    但「失败停了」不等于「定上了」：tagloc 放弃时会打 Stop Over，之后一条
    Failed 都不再有，光看日志就会判成功。所以还要叠加「位姿是活的」这条。
    """
    st = state._hd_localized
    now = time.time()
    if st.get("at") and now - st["at"] < max_age:
        return bool(st["ok"])
    # tagloc 自己都没在跑，别谈定位。
    if now - state._hd_alive["at"] > 5.0:
        st.update(ok=False, at=now)
        return False
    marks = _tagloc_reloc_marks()
    fail = marks["failed"]
    # since：从这一刻起才算数（切图/建图/停定位之后）。0 表示这一轮没做过任何操作。
    since = float(st.get("since") or 0.0)
    since_age = now - since if since else None
    if fail is None:
        # 这个日志文件里一条 Failed 都没有 = 还没开始定位（刚启动/刚换图）。
        ok = False
    elif fail <= FAIL_IDLE_SECONDS:
        ok = False                      # 失败循环还在转
    elif since_age is not None and since_age < FAIL_IDLE_SECONDS and fail > since_age:
        # 操作之后日志还没给出新结论，别拿操作前的旧 Failed 当「已经稳了」。
        ok = False
    else:
        ok = True
    # 「失败循环停了」还可能是另一种情况：tagloc 放弃重试后打了 Stop Over，
    # 之后一条 Failed 都不再输出。这时只看日志会判成「定上了」，可 slam 那边
    # 压根没有 odom / GetOdomInfo，位姿根本取不到——现场表现就是页面写着
    # 「定位成功」，点「去这里」却报「没有当前位姿」。所以必须再要求位姿本身
    # 是活的：_refresh_once 每 1.5 秒取一次，4 秒都没取到就说明没真定上。
    if ok:
        pose = state._hd_pose
        if not pose.get("ok") or now - float(pose.get("at") or 0.0) > 4.0:
            ok = False
    if ok != st.get("ok"):
        _trace("hd localized -> %s（failed距%s，since %s）"
               % (ok, "无" if fail is None else "%.0fs" % fail,
                  "无" if since_age is None else "%.0fs前" % since_age))
    if ok and not st.get("ok"):
        # 从「没定上」变成「定上了」。这时 tagloc 有真实位姿，顺手存一次重启基线，
        # 省得下回重启机器人还得手动点一次。
        threading.Timer(5.0, _remember_pose).start()
    st.update(ok=ok, at=now)
    return ok


def _mark_need_manual_reloc(reason):
    """把「已定位」清掉，等人来点。只改内存状态，**不发任何重定位请求**。

    普通图和高精度图坐标系数值完全不同，互切后拿旧位姿去猜必然定错，
    所以模式互切一律要求人工确认位置（现场要求）。
    """
    state._hd_localized.update(ok=False, at=0.0, since=time.time())
    state._hd_pose.update(ok=False, at=time.time())
    state._hd_reloc.update(uuid="", result=None, reason="", at=0.0)
    # 本轮不再续定位：切模式说明人已经在操作了，别抢在人的前面发请求。
    state._hd_resume.update(done=True, note=reason)
    _trace("need manual reloc: %s" % reason)


def _resume_localization():
    """程序启动后，用上次存下来的位姿把定位续上——**整个进程只做一次**。

    现场要求：机器人重启后我们启动程序，定位要能自己续上；但除此之外不许自己
    重定位（模式互切、tagloc 重启、切图之后都得由人手动点一次）。

    普通模式和高精度模式各有自己的基线和话题，坐标系数值不能混用：
    普通走 /slam/global_loc_request（map_last_pose.json），
    高精度走 /hd_slam/global_loc_request（hd_last_pose.json）。

    「只做一次」是指**只发一次成功的请求**：开机头几十秒 tagloc/定位服务可能还没
    起好，发不出去就在启动窗口内再试（这只是等栈就绪，不是在替人重定位）。
    窗口过后还没发成就明确提示手动点，绝不周期性重试。
    """
    if state._hd_resume["done"]:
        return
    # 上次选的模式还没恢复完：这时按默认的「普通」去续会续错，等下一轮。
    if not state._nav_mode.get("restored"):
        return
    if state._hd_mapping["active"]:
        return                                   # 建图中不碰定位
    now = time.time()
    first = float(state._hd_resume.get("first_at") or 0.0)
    if not first:
        state._hd_resume["first_at"] = now
        first = now
    if now - first > RESUME_WINDOW:
        if state._hd_resume.get("sent_at") or state._hd_resume.get("tries"):
            note = "续定位发了 %s 次但没定上，请手动重定位" % (state._hd_resume.get("tries") or 1)
        else:
            note = "启动续定位超时，请手动重定位"
        state._hd_resume.update(done=True, note=note)
        _trace("resume timeout")
        return
    if not state._nav_mode["precision"]:
        _resume_map_localization()
        return
    # 位姿已经在了（平板先定过 / tagloc 自己续上了），就不用我们补。
    if hd_localized():
        state._hd_resume.update(done=True, note="")
        return
    last = _load_last_pose()
    if last is None:
        state._hd_resume.update(done=True, note="没有可续的基线，请手动重定位")
        _trace("resume skip: 没有高精度基线")
        return
    x, y, yaw, map_id = last
    cur = _current_hd_id()
    if cur is None:
        return                                   # 图列表还没读到，下一轮再看
    if int(cur) != int(map_id):
        state._hd_resume.update(done=True, note="基线属于另一张图，请手动重定位")
        _trace("resume skip: 上次在图 %s，当前图 %s" % (map_id, cur))
        return
    try:
        _hd_loc_task(start=True)
        state._hd_reloc.update(uuid="", result=None, reason="", at=0.0)
        out = hd_relocalize(x, y, yaw, has_pose=True)
        # 记住这一条是我们发的，应答失败时要能认出来、把基线作废（见 _on_hd_loc_rsp）。
        state._hd_resume.update(done=True, at=time.time(), uuid=str((out or {}).get("uuid") or ""),
                               note="已按上次位姿续定位")
        _trace("resume reloc: map=%s guess=%.2f,%.2f uuid=%s" % (map_id, x, y, out.get("uuid")))
    except Exception as exc:
        # 发不出去通常是服务还没起好：不置 done，启动窗口内下一轮再试。
        state._hd_resume["note"] = "续定位没发出去，等定位服务就绪"
        _trace("resume reloc failed: %s" % exc)


def _resume_map_localization():
    """普通模式的一次性续定位：按上次存的地图系位姿发一条 global_loc_request。"""
    from .frames import load_map_pose, loc
    from .localize import _relocalize

    # 已经有可信定位了就别动：平板可能刚定过、或 SLAM 自己续上了。
    # 这时再按旧基线发一条，轻则失败把好基线删掉，重则把正在用的定位打乱。
    try:
        snap = loc()
    except Exception:
        snap = {}
    if snap.get("ok") and int(snap.get("confidence") or 0) >= config.LOC_CONF_MIN:
        state._hd_resume.update(done=True, note="")
        _trace("resume skip: 普通定位已有效 conf=%s" % snap.get("confidence"))
        return

    # 已经发出去、正在等结果：只认「定位真的起来了」，不认「请求发出去了」。
    sent_at = float(state._hd_resume.get("sent_at") or 0.0)
    if sent_at:
        if time.time() - sent_at < RESUME_CONFIRM:
            return
        tries = int(state._hd_resume.get("tries") or 1)
        if tries >= RESUME_MAX_TRIES:
            state._hd_resume.update(
                done=True,
                note="续定位发了 %d 次都没定上，请手动重定位" % tries,
            )
            _trace("resume not confirmed after %d tries" % tries)
            return
        # 没定上就再发一次。底盘刚上电时头几次请求会被丢掉，光等是等不来的。
        _trace("resume retry %d after %.0fs" % (tries + 1, RESUME_CONFIRM))
        state._hd_resume["sent_at"] = 0.0           # 落下去重新发

    # 没里程计**不代表不能重定位**：续定位就是"给个初始位姿"，靠激光匹配收敛，
    # 定位里程计反而是定上之后才有的。以前这里直接 return，等于"没定位 → 不发重定位
    # → 永远没有定位"的死锁，现场表现是上电后怎么等都续不上，只能人手点一次
    # （2026-11-27：11:18~11:50 一直停在这，手点一次立刻好）。
    # 现在只把原因记进 note，请求照发，靠上面的重试兜底。
    odom_err = str(snap.get("error") or "")

    last = load_map_pose()
    if last is None:
        state._hd_resume.update(done=True, note="没有可续的基线，请手动重定位")
        _trace("resume skip: 没有普通模式基线")
        return
    x, y, yaw, map_id = last
    try:
        cur = int(state._maps.get_curr_map().id)
    except Exception:
        return                                   # 图列表还没读到，下一轮再看
    if cur != int(map_id):
        state._hd_resume.update(done=True, note="基线属于另一张图，请手动重定位")
        _trace("resume skip: 普通图 %s → %s" % (map_id, cur))
        return
    try:
        out = _relocalize(x, y, yaw, has_pose=True, map_id=cur)
        # 记住这一条是我们发的：应答失败时要能认出来、把普通模式基线作废。
        # done 先不置位——要等位姿真的定上（见上面的确认分支）。
        tries = int(state._hd_resume.get("tries") or 0) + 1
        note = "续定位请求已发出，等定位收敛"
        if odom_err:
            note += "（底盘里程计未就绪：%s）" % odom_err
        state._hd_resume.update(at=time.time(), sent_at=time.time(), tries=tries,
                                uuid=str((out or {}).get("uuid") or ""),
                                note=note)
        _trace("resume reloc(map): map=%s try=%d guess=%.2f,%.2f uuid=%s"
               % (cur, tries, x, y, (out or {}).get("uuid")))
    except Exception as exc:
        # 发不出去就留着基线，启动窗口内下一轮再试（服务可能还没起好）。
        state._hd_resume["note"] = "续定位没发出去，等定位服务就绪"
        _trace("resume reloc(map) failed: %s" % exc)
