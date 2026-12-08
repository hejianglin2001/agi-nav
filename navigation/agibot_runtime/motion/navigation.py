"""去点与到点监控。

一个导航点可能有两种坐标解释（page / odom 镜像），`_goal_candidates` 会先按
打点标记选，再按栅格空闲度排序；`_goto` 依次尝试，只要车没真的动 4cm 就换下
一个解释重发，避免"任务在跑、车在原地蹭"。

到点用官方控制器即可（约 1.5–5cm），前端监视只在"贴合后又走开"时软停防蹭。
"""
import json
import math
import os
import threading
import time

import agibot_gdk

from .. import config

from ..base import state
from .chassis import (
    _release_remote_for_nav, _safe_cancel, _take_chassis, _teleop_disable, _twist, _wait_task,
)
from ..pose.frames import _curr_pose_cached, _fresh_odom, _loc, _pose, _robot_xy, _task
from ..base.geometry import _wrap
from ..map.points import (
    _clearance, _free_score, _point_frame, _point_frame_mark, _point_names, _segment_clear,
    _stored_xy,
)
from ..base.state import _arrive, _teleop
from ..base.trace import _trace
from . import guard
from .resume import allowed as resume_allowed
from .tuning import _restore_goal_tolerance_files


def _navi_fail_reason(msg):
    msg = str(msg or "")
    # 终点被占：导航 1.2.26 把文案从 `No valid path could be found: goal occupied`
    # 改成了 `Goal (1.23, 5.67) is occupied` —— 小写的 "goal occupied" 匹配不上了，
    # 不认出来就会把英文原样丢给用户。起点是另一条 `Start (...) is occupied`，
    # 意思是"车自己在障碍里"，处理方式完全不同（挪车 vs 换点），必须分开。
    low = msg.lower()
    if low.startswith("start (") and "is occupied" in low:
        return "车当前落在障碍/膨胀区里，先挪开车再导航"
    if "goal occupied" in low or (low.startswith("goal (") and "is occupied" in low) \
            or ("is occupied" in low and low.find("goal") >= 0):
        return "目标在障碍/膨胀区上，换个空地打点"
    if "control sequence" in msg:
        # 全局路径是通的（规划器 1ms 就出了路径），失败在局部控制器 MPPI：
        # 所有采样轨迹都被代价地图判成碰撞/无效。车身 0.77×0.59m，贴墙或点太近就会这样。
        # 但如果是"车没动、位姿却在变"，MPPI 会以为车在墙里，同样算不出轨迹 ——
        # 这时再怎么挪都没用，得先重定位。
        if time.time() - state._drift["log_at"] < 30.0:
            return "定位在漂（车没动、位置却在变），先重定位再导航"
        return "算不出可行轨迹：车或目标离障碍太近（车身 0.77×0.59m）"
    if "No valid path" in msg or "failed to create plan" in msg:
        return "路径被挡或目标不可达，换个空地打点"
    line = msg.strip().splitlines()[0] if msg.strip() else ""
    return line or ""


def _goal_candidates(map_id, info, point_id, gx, gy):
    """去点候选：NormalNavi 与 get_curr_pose 同系（≈底图/画面），不是 /slam/odom。

    同一个点可能是两版程序写的：
    - 新写：库内原值就是该系（tag=page）
    - 旧写：库内是里程计镜像，要翻一次（tag=odom_flip）
    先看打点时的标记；没有标记就按「哪套落在空闲区」整图投票。
    候选再按格子空闲度排序，避免把目标发进墙里让规划器原地打转。
    """
    sample = _fresh_odom()
    cx, cy, live = _robot_xy(sample)
    page_robot = (cx, cy) if cx is not None else (None, None)

    guide = next((item for item in info.guide_pts if int(item.id) == int(point_id)), None)
    mode = _point_frame(map_id, guide) if guide is not None else "odom"
    why = "marked" if _point_frame_mark(map_id, point_id) in ("page", "odom") else "grid-guess"

    raw = (float(gx), float(gy))
    sx, sy, _syaw = _stored_xy(map_id, guide) if guide is not None else (gx, gy, 0.0)
    converted = (sx, sy)
    if mode == "odom":
        primary, second, ptag, stag = converted, raw, "converted", "raw"
    else:
        primary, second, ptag, stag = raw, converted, "map", "converted"

    # 目标与机器人都已经在地图系，不需要再按机器人位置做偏移补偿。
    ordered = [(ptag, primary), (stag, second)]
    out = []
    seen = set()
    for tag, xy in ordered:
        key = (round(xy[0], 3), round(xy[1], 3))
        if key in seen:
            continue
        seen.add(key)
        out.append((tag, float(xy[0]), float(xy[1]), _free_score(map_id, xy[0], xy[1])))
    # 只把「落在障碍里」的候选降到最后，其余保持首选解释在前（稳定排序）。
    out.sort(key=lambda item: 0 if item[3] > 0 else 1)
    _trace("goto frame map=%s point=%s mode=%s %s cands=%s" % (map_id, point_id, mode, why, out))
    robot = {"x": float(cx), "y": float(cy)} if cx is not None else None
    return out, primary, page_robot, robot, mode


# 高精度点不用再逐点问 GDK 了：/hd_slam/get_map_rsp 一次就把栅格和引导点
# 全带回来（hdslam._on_hd_map 会灌进 _hd_points）。这里只留一个同步兜底，
# 调用方都已经持有 state._lock，所以直接问，不要起子进程。
def _hd_points(force=False, max_age=3.0):
    """高精度点列表：优先读缓存，force 或过期才同步问一次 HD 地图。"""
    from ..pose.hdslam import hd_map_info

    cache = state._hd_points
    now = time.time()
    if force or cache["value"] is None or now - cache["at"] > max_age:
        hd_map_info(max_age=0.0 if force else max_age)
    return state._hd_points["value"] or []


def _hd_point_pose(point_id):
    """取高精度点的位姿，缓存里没有就扫一次。"""
    def find():
        for p in (state._hd_points["value"] or []):
            if int(p["id"]) == int(point_id):
                return p
        return None

    hit = find()
    if hit is None:
        _hd_points(force=True)
        hit = find()
    return hit


def nav_mode():
    """纯内存返回：这里一次 GDK 都不调，避免把每秒一次的轮询卡死。"""
    return {
        "precision": bool(state._nav_mode["precision"]),
        "hd_points": [{"id": p["id"], "name": p.get("name", ""),
                       "x": round(p["x"], 3), "y": round(p["y"], 3),
                       "yaw": round(float(p.get("yaw") or 0.0), 4)}
                      for p in (state._hd_points["value"] or [])],
    }


def _load_nav_mode():
    """启动时恢复上次选的导航模式。读不到就当普通，不要因为读盘失败卡住启动。"""
    try:
        with open(config.NAV_MODE_FILE) as handle:
            data = json.load(handle)
        state._nav_mode["precision"] = bool(data.get("precision"))
    except (OSError, ValueError, TypeError):
        state._nav_mode["precision"] = False


def _persist_nav_mode():
    """写 nav_mode.json。

    先写临时文件再 `os.replace`：这是断电/重启场景，直接覆盖原文件的话，
    在写一半时掉电会留下半截 JSON，启动时解析失败就退回普通模式了。
    """
    path = config.NAV_MODE_FILE
    tmp = path + ".tmp"
    try:
        with open(tmp, "w") as handle:
            json.dump({"precision": bool(state._nav_mode["precision"])}, handle)
            handle.flush()
            os.fsync(handle.fileno())
        os.replace(tmp, path)
    except OSError as exc:
        _trace("persist nav_mode: %s" % exc)


def set_nav_mode(precision):
    want = bool(precision)
    changed = want != bool(state._nav_mode["precision"])
    state._nav_mode["precision"] = want
    _persist_nav_mode()
    from ..pose.hdslam import _mark_need_manual_reloc, hd_cloud, hd_map_info

    # 高精度点云就是它的"地图底色"：切过来就开，切回去就关，别一直挂着推流。
    # 但建图中绝不能开——建图 + 推点云会把 tagloc 的 IMU 线程饿死（实验证实）。
    safe = state._nav_mode["precision"] and not state._hd_mapping["active"]
    try:
        hd_cloud("start" if safe else "stop")
    except Exception as exc:
        _trace("hd cloud switch: %s" % exc)
    if state._nav_mode["precision"]:
        # 顺手拉一次图和点，不用等后台线程那 1.5 秒。
        try:
            hd_map_info(max_age=0.0)
        except Exception as exc:
            _trace("hd map switch: %s" % exc)
    if changed:
        # 模式互切必须由人重新确认位置：普通图和高精度图不是一个坐标系，
        # 拿旧位姿猜过去必然定错（实测偏 0.9m）。这里只清状态，绝不自动发请求。
        try:
            _mark_need_manual_reloc(
                "已切到%s模式，请手动重定位" % ("高精度" if want else "普通")
            )
        except Exception as exc:
            _trace("nav_mode reloc reset: %s" % exc)
    out = nav_mode()
    _trace("nav_mode precision=%s hd_cached=%s" % (out["precision"], len(out["hd_points"])))
    return out


def scan_hd_points():
    """手动刷新高精度点（会起子进程，几秒钟）。"""
    pts = _hd_points(force=True)
    out = nav_mode()
    _trace("hd scan done n=%s" % len(pts))
    return out


def _hp_fail_reason(msg):
    """高精度链路失败 → 人话。和 MPPI 那套失败原因不一样，别混用。"""
    msg = str(msg or "")
    if "startHighPrecisionLocalization" in msg or "high precision localization" in msg:
        return ("高精度定位没起来：车得能看见工位反光条（强度≥200），"
                "或者先在平板进一次高精度模式再回来")
    if "to target" in msg:
        return "高精度定位的 target 坐标系停了（过期）：在平板重开一次高精度模式"
    if "No valid path" in msg or "failed to create plan" in msg:
        return "高精度是直线规划，不绕障碍：车和这个点之间要空出来"
    line = msg.strip().splitlines()[0] if msg.strip() else ""
    return line or ""


def _goto_hd(point_id):
    """高精度去点：厂家 HighPrecisionNaviToGoal（Direct 直线 + ALILQRTarget）。

    和 normal_navi 最大的区别是不看障碍代价地图、末端直接精确对位，
    所以到点附近不会再出现"原地蹭"。代价是它真的不绕障碍，路上必须通畅。
    """
    if _teleop["enabled"]:
        _trace("goto_hd reject teleop_on point=%s" % point_id)
        raise RuntimeError("先退出手动，再开到导航点")
    _release_remote_for_nav()
    # 上一个任务没结束就别再发，否则两个任务抢底盘。
    try:
        prev = state._pnc.get_task_state()
        if int(getattr(prev, "state", 0) or 0) in (1, 2, 3, 4, 5, 6):
            _safe_cancel(prev)
            _wait_task(lambda t: int(getattr(t, "state", 0) or 0) in (0, 7, 8, 9), seconds=3.0)
            time.sleep(0.15)
    except Exception as exc:
        _trace("goto_hd preempt cancel err=%s" % exc)
    # 高精度导航要的是 tagloc 的位姿，不是普通 SLAM 的 get_curr_pose——高精度模式下
    # 普通那套根本没定位（现场就是：平板定好了，网页一直报「没有当前位姿」）。
    if state._nav_mode["precision"]:
        hd = state._hd_pose
        if not hd.get("ok") or time.time() - float(hd.get("at") or 0) > 3.0:
            _trace("goto_hd no hd pose: %s" % ({k: hd.get(k) for k in ("ok", "x", "y", "at")}))
            raise RuntimeError("没有当前位姿，不能开过去（高精度要在平板上完成重定位）")
    elif not _pose().get("ok"):
        raise RuntimeError("没有当前位姿，不能开过去")
    gp = _hd_point_pose(point_id)
    if gp is None:
        _trace("goto_hd missing point=%s" % point_id)
        raise RuntimeError("高精度地图里没有这个点（先在平板上录一个高精度点，再点「刷新高精度点」）")

    target = agibot_gdk.Pose()
    target.position.x = float(gp["x"])
    target.position.y = float(gp["y"])
    target.position.z = float(gp["z"])
    target.orientation.x = float(gp["qx"])
    target.orientation.y = float(gp["qy"])
    target.orientation.z = float(gp["qz"])
    target.orientation.w = float(gp["qw"])
    _trace("goto_hd begin point=%s goal=%.3f,%.3f" % (point_id, float(gp["x"]), float(gp["y"])))
    req = agibot_gdk.HighPrecisionNaviExReq()
    req.target = target
    req.timestamp_ns = 0
    req.frame_id = "target"
    req.type = 2
    req.resp_timeout_ms = 30000
    req.exec_timeout_ms = 60000
    # 厂家这个调用偶尔会立刻返回失败（现场 18:02 那次：det 空、耗时不到 1 秒、
    # 车压根没动）。同一条指令重发一次就好，重发的是同一个目标点，没有风险。
    last = None
    for attempt in (1, 2):
        try:
            state._pnc.high_precision_navi_ex(req)
            last = None
            break
        except Exception as exc:
            last = exc
            detail = ""
            try:
                detail = str(_task().get("message") or "").strip()
            except Exception:
                pass
            _trace("goto_hd exception point=%s try=%d exc=%s detail=%s"
                   % (point_id, attempt, exc, detail[:120]))
            if attempt == 2:
                raise RuntimeError(_hp_fail_reason(detail) or "高精度导航没发出去")
            # 先把可能挂在任务里的旧状态清掉，再重发
            try:
                prev = state._pnc.get_task_state()
                if int(getattr(prev, "state", 0) or 0) in (1, 2, 3, 4, 5, 6):
                    _safe_cancel(prev)
                    _wait_task(lambda t: int(getattr(t, "state", 0) or 0) in (0, 7, 8, 9),
                               seconds=2.0)
            except Exception:
                pass
            time.sleep(0.5)

    begin = time.time()
    while time.time() - begin < 90.0:
        time.sleep(0.25)
        t = _task()
        st = int(t.get("state") or 0)
        msg = str(t.get("message") or "")
        if st == 9:
            _trace("goto_hd done point=%s took=%.1fs" % (point_id, time.time() - begin))
            return {
                "id": int(gp["id"]),
                "name": "高精度点 %d" % int(gp["id"]),
                "move": "high_precision",
                "tag": "high_precision",
                "send": [round(float(gp["x"]), 3), round(float(gp["y"]), 3)],
                "dist": None,
            }
        if st in (7, 8):
            _trace("goto_hd fail point=%s state=%s msg=%s" % (point_id, st, msg[:120]))
            raise RuntimeError(_hp_fail_reason(msg) or ("高精度导航结束 state=%s" % st))
    raise RuntimeError("高精度导航超时（90s）：先确认定位还在，再确认路上没挡")


def _goto(map_id, point_id):
    if _teleop["enabled"]:
        _trace("goto reject teleop_on point=%s map=%s" % (point_id, map_id))
        raise RuntimeError("先退出手动，再开到导航点")
    _release_remote_for_nav()
    # 清掉上一次失败/卡住的导航（含 state=2 仍带 control sequence 的）。
    try:
        prev = state._pnc.get_task_state()
        ptype = int(getattr(prev, "type", 0) or 0)
        pstate = int(getattr(prev, "state", 0) or 0)
        pmsg = str(getattr(prev, "message", "") or "")
        if ptype == 1 and (pstate in (1, 2, 3, 4, 5, 6) or "control sequence" in pmsg):
            _safe_cancel(prev)
            _wait_task(
                lambda t: int(getattr(t, "type", 0) or 0) != 1
                or int(getattr(t, "state", 0) or 0) in (0, 7, 8, 9),
                seconds=3.0,
            )
            time.sleep(0.15)
    except Exception as exc:
        _trace("goto preempt cancel err=%s" % exc)
    loc = _loc()
    # 以平板为准：有置信度即可去点。本地 md 里 loc_state==0 才成功是错的；
    # 平板显示定位成功时常见 loc_state=1 且 confidence=80。
    if not loc.get("ok") or int(loc.get("confidence") or 0) <= 0:
        _trace("goto reject no_loc point=%s map=%s loc=%s" % (point_id, map_id, loc))
        raise RuntimeError("还没有定位，先在图上对好位置再重定位")
    # 车没动位姿跳一下：记下来，但不要在这里把这次调用判死。
    # 冰箱这类平面会让定位来回跳十几厘米，计数一到 2，Agent 的 /goto 还没发车
    # 就被拒，测试显示「尚未开始」。位姿过滤已经把显示钉在上一帧好位置；
    # 底盘自己的定位若把车算进墙里，这次规划会失败，走下面已有的后台重发，
    # 跳回来就能走。车真的落在障碍格上，由紧接着的 robot_in_wall 拦。
    if (time.time() - state._drift["log_at"] < 10.0
            and int(state._drift["n"]) >= 2):
        _trace("goto drift noted point=%s map=%s n=%s（仍发车）" % (
            point_id, map_id, state._drift["n"]))
    # 定位和地图对不上：车自己所在格在静态地图里是障碍/膨胀区 → MPPI 一定算不出轨迹。
    # 这不是"离障碍太近"，是位姿错了，挪车没用。
    rx0, ry0, _live0 = _robot_xy()
    if rx0 is not None and _free_score(int(map_id), rx0, ry0) == 0:
        _trace("goto reject robot_in_wall point=%s robot=%.3f,%.3f" % (point_id, rx0, ry0))
        raise RuntimeError("定位和地图对不上（车在地图里落到了墙上），先重定位")
    current = state._maps.get_curr_map()
    if int(map_id) != int(current.id):
        _trace("goto reject wrong_map want=%s curr=%s" % (map_id, current.id))
        raise RuntimeError("先切换成这张地图")
    info = state._maps.get_map(int(map_id))
    guide = next((item for item in info.guide_pts if int(item.id) == int(point_id)), None)
    if guide is None:
        _trace("goto reject missing_point point=%s map=%s" % (point_id, map_id))
        raise RuntimeError("这张图上没有这个点")
    if int(guide.type) != 0:
        raise RuntimeError("这个点不是导航点")
    gx = float(guide.pt.position.x)
    gy = float(guide.pt.position.y)
    gz = float(guide.pt.orientation.z)
    gw = float(guide.pt.orientation.w)
    # 点里存的是四元数（x=y=0），yaw = 2·atan2(z, w)。微调补位要按这个把车摆正，
    # 否则"位置到位、航向歪着"，用户看到的就是没到点。
    goal_yaw = math.atan2(2.0 * gw * gz, 1.0 - 2.0 * gz * gz)
    if not _pose().get("ok"):
        raise RuntimeError("没有当前位姿，不能开过去")
    candidates, map_goal, page_robot, curr, mode = _goal_candidates(
        int(map_id), info, int(point_id), gx, gy
    )
    dist = None
    try:
        if curr is not None:
            dist = min(math.hypot(curr["x"] - c[1], curr["y"] - c[2]) for c in candidates)
        elif page_robot[0] is not None:
            dist = math.hypot(map_goal[0] - page_robot[0], map_goal[1] - page_robot[1])
    except Exception:
        dist = None
    task_before = _task()
    name = _point_names(info.id).get(int(guide.id), "")
    if dist is not None and dist < 0.08:
        _trace("goto warn already_near_goal dist=%.3f (可能看起来不动)" % dist)

    last_reason = ""
    last_block = None       # 最后一个候选的"被挡"信息，循环后用它起后台重试
    for tag, nx, ny, free in candidates:
        _trace(
            "goto begin point=%s name=%s map=%s tag=%s free=%s mode=%s stored=%.3f,%.3f send=%.3f,%.3f page_robot=%.3f,%.3f curr=%.3f,%.3f dist=%.3f loc=%s/%s teleop=%s task=%s/%s/%s"
            % (
                point_id,
                name,
                map_id,
                tag,
                free,
                mode,
                gx,
                gy,
                nx,
                ny,
                float(page_robot[0] or 0),
                float(page_robot[1] or 0),
                float(curr["x"]) if curr else 0.0,
                float(curr["y"]) if curr else 0.0,
                float(dist if dist is not None else -1),
                loc.get("state"),
                loc.get("confidence"),
                _teleop["enabled"],
                task_before.get("state"),
                task_before.get("type"),
                (task_before.get("message") or "")[:80],
            )
        )
        req = agibot_gdk.NaviReq()
        req.target.position.x = float(nx)
        req.target.position.y = float(ny)
        req.target.position.z = float(guide.pt.position.z)
        req.target.orientation.x = float(guide.pt.orientation.x)
        req.target.orientation.y = float(guide.pt.orientation.y)
        req.target.orientation.z = gz
        req.target.orientation.w = gw
        try:
            state._pnc.normal_navi(req)
        except Exception as exc:
            detail = ""
            try:
                detail = str(_task().get("message") or "").strip().splitlines()[0]
            except Exception:
                detail = ""
            _trace("goto exception tag=%s exc=%s detail=%s" % (tag, exc, detail))
            last_reason = _navi_fail_reason(detail) or str(exc)
            continue
        # 任务已接手：挂上卡顿留痕（只在真的中途停住时才写 trace）。
        _start_stall_watch(nx, ny, point_id)
        # 规划失败常在 1–3s 后才进 message。更要紧的是「状态在跑但车没动」= 原地蹭：
        # 只要没有真的位移，就不算在开，换另一种坐标解释重试。
        #
        # **位移必须用 get_curr_pose（地图系真值），不能用 _fresh_odom**：
        # 实测（2026-11-03 11:45 机器人上核对）/slam/odom 只有 **0.2Hz（5 秒一帧）**，
        # 而 _fresh_odom 的 max_age 正是 5.0s，于是它一直认为缓存那帧"新鲜"、
        # 从不主动去 GDK 拉新值。下面这个观察窗口也是 5s（20 拍 × 0.25s），
        # 窗口里最多拿到同一帧 → moved 恒为 0 → 车刚起步就被判"车没动：原地打转"
        # （现场日志：map 系实际走了 0.196m，moved 却只有 0.006）。
        sp = _robot_xy()
        sx = None if sp[0] is None else float(sp[0])
        sy = None if sp[0] is None else float(sp[1])
        syaw = float(sp[2]["yaw"]) if (sp[2] and sp[2].get("yaw") is not None) else None
        need_move = True
        if curr is not None:
            need_move = math.hypot(curr["x"] - nx, curr["y"] - ny) > 0.10
        elif sx is not None:
            need_move = math.hypot(sx - nx, sy - ny) > 0.10
        failed = False
        stuck = False
        moved = 0.0
        turned = 0.0        # 原地转航向也算"在动"，0.1m/s 限速下起步常是纯转向
        task_after = _task()
        seen_running = False
        for _ in range(20):
            time.sleep(0.25)
            task_after = _task()
            if task_after.get("stale"):
                # 这一拍 GDK 没读到（见 frames._task），别据此判失败
                continue
            msg = str(task_after.get("message") or "")
            st = int(task_after.get("state") or 0)
            typ = int(task_after.get("type") or 0)
            if typ == 1 and st in (1, 2, 3, 4, 5, 6):
                seen_running = True
            if (
                "control sequence" in msg
                or "goal occupied" in msg
                or "No valid path" in msg
            ):
                failed = True
                last_reason = _navi_fail_reason(msg)
                break
            if st in (7, 8):
                # 关键：**只有亲眼看到这个任务跑起来过**，7/8 才是这次发送的结局。
                # 刚发出去时任务状态可能还是上一个任务的终态（实测 2026-11-03 11:01：
                # 上一轮 state=9，重发后 1.5s 读到 state=8 + 空 message，被判成
                # "导航结束 state=8"，其实新任务还没登记上 —— 白白放弃一次）。
                if not seen_running:
                    continue
                failed = True
                last_reason = _navi_fail_reason(msg) or ("导航结束 state=%s" % st)
                break
            if st == 9:
                break
            # 位移用地图系真值（见上面 sx 的注释：odom 只有 0.2Hz，5s 窗口里不更新）。
            cx, cy, clive = _robot_xy()
            if cx is not None and sx is not None:
                moved = max(moved, math.hypot(float(cx) - sx, float(cy) - sy))
                if syaw is not None and clive and clive.get("yaw") is not None:
                    turned = max(turned, abs(_wrap(float(clive["yaw"]) - syaw)))
            if st in (1, 2, 3, 4, 5, 6):
                if moved >= 0.04 or turned >= 0.15 or not need_move:
                    break
        else:
            msg = str(task_after.get("message") or "")
            st = int(task_after.get("state") or 0)
            if "control sequence" in msg or "goal occupied" in msg or "No valid path" in msg:
                failed = True
                last_reason = _navi_fail_reason(msg) or ("导航结束 state=%s" % st)
            elif not seen_running:
                # 5s 都没看到任务跑起来：req 被拒（上一个任务没清干净 / GDK 忙）。
                failed = True
                last_reason = "任务没起来（规划器没接手）"
            elif need_move and moved < 0.04 and turned < 0.15 and st in (1, 2, 3, 4, 5, 6):
                stuck = True
                last_reason = "车没动：目标不可达或原地打转"
                _trace("goto stuck point=%s tag=%s moved=%.3f turned=%.2f state=%s msg=%s" % (
                    point_id, tag, moved, turned, st, msg[:80]))
        px2, py2, _live2 = _robot_xy()
        if px2 is None:
            px2, py2 = 0.0, 0.0
        _trace(
            "goto after point=%s tag=%s send=%.3f,%.3f robot=%.3f,%.3f moved=%.3f task_state=%s task_type=%s msg=%s failed=%s stuck=%s"
            % (
                point_id,
                tag,
                nx,
                ny,
                px2,
                py2,
                moved,
                task_after.get("state"),
                task_after.get("type"),
                (task_after.get("message") or "")[:120],
                failed,
                stuck,
            )
        )
        if failed or stuck:
            try:
                cur = state._pnc.get_task_state()
                if int(getattr(cur, "type", 0) or 0) == 1 and int(getattr(cur, "state", 0) or 0) in (1, 2, 3, 4, 5, 6):
                    _safe_cancel(cur)
                    _wait_task(
                        lambda t: int(getattr(t, "type", 0) or 0) != 1
                        or int(getattr(t, "state", 0) or 0) in (0, 7, 8, 9),
                        seconds=2.0,
                    )
                    time.sleep(0.15)
            except Exception:
                pass
            # MPPI 配的是 Ackermann + max_reverse_vel=0（不许倒车），所以"点就在旁边/侧后方"
            # 它连一条合法轨迹都算不出来，直接报 No valid control sequence。
            # 底盘本身是全向的（vx/vy 都能直接给），这种情况自己闭环挪过去，
            # 不要再让用户去挪车或者重新打点。
            near = _fallback_micro(nx, ny, int(map_id), goal_yaw)
            if near is not None:
                return near
            blocked = _looks_blocked(msg, st, last_reason)
            last_block = (nx, ny, gz, gw, tag, blocked, msg, st, float(guide.pt.position.z))
            continue
        if not state._goal_tol_restored:
            _restore_goal_tolerance_files()
        # 到点监视与发送目标同一 map/curr 系。
        clear = _clearance(int(map_id), nx, ny)

        def _resend(nx=nx, ny=ny, gz=gz, gw=gw, pz=float(guide.pt.position.z)):
            """重发同一个目标（被动态障碍堵死、人走开后继续走）。

            必须沿用**这一次**的坐标解释（tag）和朝向，否则重发会跑到别的地方去。
            每次新建 NaviReq：GDK 那边会持有这个对象，复用同一个有被改坏的风险。
            """
            req2 = agibot_gdk.NaviReq()
            req2.target.position.x = float(nx)
            req2.target.position.y = float(ny)
            req2.target.position.z = pz
            req2.target.orientation.x = float(guide.pt.orientation.x)
            req2.target.orientation.y = float(guide.pt.orientation.y)
            req2.target.orientation.z = gz
            req2.target.orientation.w = gw
            state._pnc.normal_navi(req2)
            _trace("goto resend point=%s tag=%s send=%.3f,%.3f" % (point_id, tag, nx, ny))

        _start_arrive_watch((nx, ny), (nx, ny), point_id, name, int(map_id), goal_yaw,
                            resend=_resend)
        return {
            "id": int(guide.id),
            "name": name,
            "move": "nav",
            "dist": dist,
            "send": [nx, ny],
            "tag": tag,
            "arrive_xy": config.ARRIVE_XY,
            "clearance": None if clear is None else round(clear, 2),
        }

    hint = (last_reason or "导航没发出去（规划失败）") + "；把车挪到空地再试，或离墙 60cm 外重新打点"
    clear = _clearance(int(map_id), gx, gy)
    if clear is not None and clear < config.POINT_CLEAR_MIN:
        hint += "（这个点离障碍只有 %.0fcm）" % (clear * 100)

    # 走完了所有候选还不行：如果像"被挡"（No valid path / 控制器算不出轨迹 /
    # 任务直接终态），别急着甩错给用户，先在后台按 RESUME_WAIT_S 重发。
    # 现场最常见的就是"人站在路上"，人一走开就能走，让人再手动点一次很反人类。
    if last_block and last_block[5]:
        nx, ny, gz2, gw2, _tag, _blocked, _msg, _st, pz = last_block

        def _resend_later(nx=nx, ny=ny, gz=gz2, gw=gw2, pz=pz):
            # 重发 = 让厂家重新开始一个新任务，它自己的避障停车状态会被清掉。
            # 所以发之前必须用我们自己的前雷达确认车头近处真的没人，否则就是
            # "停下来之后又朝人开过去"（2026-11-03 现场那次）。
            _blocked_now, _why = guard.blocked()
            if _blocked_now:
                _trace("goto resend(later) 拒绝 point=%s %s" % (point_id, _why))
                raise RuntimeError("暂不重发：%s" % _why)
            req2 = agibot_gdk.NaviReq()
            req2.target.position.x = float(nx)
            req2.target.position.y = float(ny)
            req2.target.position.z = pz
            req2.target.orientation.x = float(guide.pt.orientation.x)
            req2.target.orientation.y = float(guide.pt.orientation.y)
            req2.target.orientation.z = gz
            req2.target.orientation.w = gw
            state._pnc.normal_navi(req2)
            _trace("goto resend(later) point=%s send=%.3f,%.3f" % (point_id, nx, ny))

        try:
            diag = point_check(int(map_id), point_id)
        except Exception as exc:
            _trace("point_check fail point=%s err=%s" % (point_id, exc))
            diag = {}
        if _retry_send_dead(int(map_id), point_id, name, (nx, ny), goal_yaw,
                            _resend_later, last_reason or "被挡住"):
            hint = ("规划器算不出路径（%s），已在后台每 %.0fs 重发一次；"
                    "人走开、路径通了就会自己继续（最多 %d 次 / %.0fs）"
                    % (last_reason or "被挡住", config.RESUME_WAIT_S,
                       config.RESUME_MAX_TRIES, config.RESUME_BUDGET_S))
            if diag.get("blocked_by_geometry"):
                # 几何上就进不去：重试基本是白等，把原因一起说清楚。
                hint += "。注意：%s" % diag.get("reason")
        else:
            hint += "（%s）" % diag.get("reason")
    raise RuntimeError(hint)


# ---------------------------------------------------------------- 行驶卡顿留痕
# 现场报"从左往右走一半轮子犹豫、不够果断"。查下来我们这层在行驶中是静默的：
# teleop 泵只在 enabled 时才发指令，goto 的"车没动"看门狗只看每段起步那 5 秒，
# 所以这个现象在我们的日志里什么都没留。这里补一条低频取样，只在真的停住时记：
# 下次复现就能拿到"停在哪、停了多久、当时厂家任务是什么状态"。
_stall = {"gen": 0}


def _start_stall_watch(gx, gy, point_id):
    _stall["gen"] += 1
    threading.Thread(target=_stall_loop,
                     args=(_stall["gen"], float(gx), float(gy), point_id),
                     daemon=True).start()


def _stall_loop(gen, gx, gy, point_id):
    last = None            # (t, x, y)
    stopped_at = 0.0       # 开始"没动"的时刻
    logged = 0.0
    while gen == _stall["gen"]:
        time.sleep(0.5)
        if gen != _stall["gen"]:
            return
        # GDK 调用一律走主锁（和 view 轮询同一套纪律）；拿不到就跳过这一拍，
        # 别为了一条诊断去跟保存/发车抢锁。
        lock = getattr(state, "_lock", None)
        if lock is not None and not lock.acquire(timeout=0.3):
            continue
        try:
            task = _task()
            if task.get("stale"):
                continue
            task_type = int(task.get("type") or 0)
            task_state = int(task.get("state") or 0)
            if task_type != 1 or task_state not in (1, 2, 3, 4, 5, 6):
                return          # 任务不在跑（到点/失败/换任务）：交给到点监控
            if _teleop["enabled"]:
                return
            cx, cy, _live = _robot_xy()
        except Exception as exc:
            # 诊断线程不能因为一次 GDK 抖动就死掉，也不能刷屏。
            if time.time() - logged > 30.0:
                logged = time.time()
                _trace("goto stall watch error: %s" % exc, history=False)
            continue
        finally:
            if lock is not None:
                lock.release()
        if cx is None:
            continue
        now = time.time()
        # 到点附近本来就慢（0.1m/s 限速 + 末端微调），别把它记成卡顿。
        if math.hypot(cx - gx, cy - gy) <= config.ARRIVE_XY + 0.30:
            return
        if last:
            _lt, lx, ly = last
            if math.hypot(cx - lx, cy - ly) < 0.02:      # 半秒没挪 2cm 就算停住
                stopped_at = stopped_at or _lt
            else:
                if stopped_at and now - stopped_at >= 1.5 and now - logged > 3.0:
                    logged = now
                    _trace("goto resumed point=%s at=%.3f,%.3f after=%.1fs"
                           % (point_id, cx, cy, now - stopped_at))
                stopped_at = 0.0
        last = (now, cx, cy)
        if stopped_at and now - stopped_at >= 1.5 and now - logged > 3.0:
            logged = now
            _trace("goto hesitating point=%s at=%.3f,%.3f left=%.2fm stopped=%.1fs "
                   "task=%s/%s msg=%s"
                   % (point_id, cx, cy, math.hypot(cx - gx, cy - gy),
                      now - stopped_at, task_type, task_state,
                      str(task.get("message") or "")[:60]))


def _yaw_ok(goal_yaw):
    """当前航向是否已经在目标航向容差内。"""
    live = _curr_pose_cached()
    if not live or goal_yaw is None:
        return True
    return abs(_wrap(float(goal_yaw) - float(live.get("yaw") or 0.0))) <= config.MICRO_YAW_TOL


def _resid_text(dist, yaw_left):
    """残差文案：位置+航向一起报，别只说"误差 3cm"却漏掉车是斜的。"""
    text = "误差 %.0fcm" % (float(dist) * 100)
    if yaw_left is not None:
        text += " / 航向 %.0f°" % abs(math.degrees(float(yaw_left)))
    return text


def _yaw_cmd(yaw_err, floor=False):
    """航向残差 → 角速度。floor=True 时给个最小值，免得到了末端顶不动。"""
    if yaw_err is None:
        return 0.0
    wz = config.MICRO_YAW_GAIN * yaw_err
    wz = max(-config.MICRO_YAW_MAX, min(config.MICRO_YAW_MAX, wz))
    if floor and abs(wz) < 0.06:
        wz = 0.06 if yaw_err > 0 else -0.06
    return wz


def _micro_adjust(goal, goal_yaw=None, reach=None):
    """官方控制器停下后还差几厘米/几度：闭环挪过去并把航向摆正。

    normal_navi 的到点容差是 5cm（SimpleGoalChecker），MPPI 在终点附近又收敛不了，
    实测常停在 5~15cm；航向更差，官方只在 TO_PARKING 阶段摆一次轮，之前停下时
    车常常还是斜的。这里用底盘遥控（request_chassis_control + move_chassis）
    以 20Hz 闭环收敛：位置误差大就先平移（顺带按比例带一点角速度），
    位置到了再原地转到目标航向，两者都进容差才收手。

    不用官方 relative_move：实测要 5cm 实走 8.2cm（超调 1.6 倍），还偶发 rsp timeout。

    返回 (位置残差, 航向残差)。残差没比调用方手里的小，就由调用方决定丢弃。
    """
    # 总开关关着就什么都不做：返回原残差，调用方会原样保留"没补位"的结果。
    if not state._micro["on"]:
        return None, None
    live = _curr_pose_cached()
    if not live or _teleop["enabled"]:
        return None, None
    reach = config.MICRO_MAX if reach is None else float(reach)

    def _err(pose):
        dx = float(goal[0]) - float(pose["x"])
        dy = float(goal[1]) - float(pose["y"])
        dist = math.hypot(dx, dy)
        yaw_err = None
        if goal_yaw is not None:
            yaw_err = _wrap(float(goal_yaw) - float(pose.get("yaw") or 0.0))
        return dx, dy, dist, yaw_err

    def _done(dist, yaw_err):
        return dist <= config.ARRIVE_XY and (
            yaw_err is None or abs(yaw_err) <= config.MICRO_YAW_TOL)

    dx, dy, best, yaw_err = _err(live)
    if _done(best, yaw_err):
        return best, yaw_err
    if best > reach:
        return best, yaw_err
    # 导航任务要真的退出（含 state=6 取消中）才能抢底盘，否则 request_chassis_control 会失败。
    _wait_task(
        lambda t: int(getattr(t, "type", 0) or 0) != 1
        or int(getattr(t, "state", 0) or 0) not in (1, 2, 3, 4, 5, 6),
        seconds=2.5,
    )
    time.sleep(0.2)
    try:
        _take_chassis()
    except Exception as exc:
        _trace("micro take chassis fail err=%s" % exc)
        return best, yaw_err
    begin = time.time()
    # 距离越远需要的平移时间越长：按限速算，再留 1.5 倍余量，别让远处补位被固定超时掐死。
    travel = best / max(config.MICRO_SPEED_MAX, 1e-6) * 1.5
    limit = max(config.MICRO_TIMEOUT_S, travel)
    if yaw_err is not None:
        limit += config.MICRO_YAW_TIMEOUT_S
    progress_at = begin
    best_yaw = None if yaw_err is None else abs(yaw_err)
    # 两段式：先平移到位置容差内，再原地摆航向。
    # 只有一段的话，"位置到了转个身又跑偏 2cm"会来回抖，最后卡在超时。
    phase = "pos"
    # 位姿本身有几毫米抖动，单帧进容差就停会停在抖动的坏样本上；
    # 连续 3 帧都在容差内才算真到位（20Hz 下多花 0.1s，几乎不影响速度）。
    settled = 0
    SETTLE_N = 3
    try:
        while time.time() - begin < limit:
            live = _curr_pose_cached()
            if not live:
                break
            dx, dy, err, yaw_err = _err(live)
            # 位置或航向任一有实质改善就算在收敛；1.5s 都不动就收手
            # （一般是底盘停障顶住了：点贴墙/有人）。
            improved = False
            if err < best - 0.002:
                best = err
                improved = True
            if yaw_err is not None and (best_yaw is None or abs(yaw_err) < best_yaw - 0.02):
                best_yaw = abs(yaw_err)
                improved = True
            if improved:
                progress_at = time.time()
            if _done(err, yaw_err):
                settled += 1
                if settled >= SETTLE_N:
                    break
            else:
                settled = 0
            if phase == "pos" and err <= config.ARRIVE_XY:
                phase = "yaw"
            elif phase == "yaw" and err > config.MICRO_YAW_DRIFT:
                # 摆航向时车身绕中心转，偶尔会把位置带偏，超了就重新贴一下。
                phase = "pos"
            if time.time() - progress_at > 1.5:
                _trace("micro stuck at %.3f yaw=%.3f phase=%s, give up" % (
                    err, yaw_err or 0.0, phase))
                break
            if phase == "pos":
                yaw = float(live.get("yaw") or 0.0)
                bx = math.cos(yaw) * dx + math.sin(yaw) * dy
                by = -math.sin(yaw) * dx + math.cos(yaw) * dy
                gain = config.MICRO_GAIN
                if err < 0.10:
                    # 最后 10cm 降增益：8cm/s 的限速下按 0.8 的增益会一路顶过头，
                    # 降一半后每帧只走约 1mm，收得进 2cm 而不是在 3cm 上下反复。
                    gain *= 0.5
                speed = min(max(gain * err, config.MICRO_SPEED_MIN), config.MICRO_SPEED_MAX)
                if err < config.ARRIVE_XY:
                    speed = 0.0
                # 平移过程中顺带对一半航向，末端就不用大角度原地转
                _twist(speed * bx / err, speed * by / err, 0.5 * _yaw_cmd(yaw_err))
            else:
                _twist(0.0, 0.0, _yaw_cmd(yaw_err, floor=True))
            time.sleep(0.05)
    except Exception as exc:
        _trace("micro servo fail err=%s" % exc)
    finally:
        try:
            _twist(0.0, 0.0, 0.0)
        except Exception:
            pass
        try:
            _teleop_disable()
        except Exception as exc:
            _trace("micro release chassis fail err=%s" % exc)
    time.sleep(0.25)
    live = _curr_pose_cached()
    if live:
        _dx, _dy, err, yaw_err = _err(live)
        best = min(best, err)
    _trace("micro done goal=%.3f,%.3f best=%.3f yaw_err=%s" % (
        goal[0], goal[1], best, "n/a" if yaw_err is None else "%.3f" % yaw_err))
    return best, yaw_err


def _fallback_micro(nx, ny, map_id, goal_yaw=None):
    """规划器放弃后自己挪过去。够得着就返回"已到点"，够不着返回 None。

    不只看目标点，整段直线都要留够空位（静态地图已知），否则自己开过去就是蹭墙。
    """
    # 总开关关着就不兜底：让 goto 照常报"规划器算不出轨迹"，用户能看到真实失败原因。
    if not state._micro["on"]:
        return None
    live = _curr_pose_cached()
    if not live:
        return None
    dist = math.hypot(float(nx) - live["x"], float(ny) - live["y"])
    if dist <= config.ARRIVE_XY or dist > config.MICRO_FALLBACK:
        return None
    clear = _clearance(map_id, nx, ny)
    if clear is not None and clear < config.MICRO_CLEAR_MIN:
        _trace("goto fallback skip: goal clear=%.2f dist=%.3f" % (clear, dist))
        return None
    # 直线沿途也得留够空位：贴着障碍开过去，地图上是"能过"，实际早就蹭上了。
    path_clear = _segment_clear(map_id, live["x"], live["y"], nx, ny)
    if path_clear is not None and path_clear < config.MICRO_CLEAR_MIN:
        _trace("goto fallback skip: path clear=%.2f dist=%.3f" % (path_clear, dist))
        return None
    _trace("goto fallback micro dist=%.3f path_clear=%s (规划器算不出轨迹)" % (dist, path_clear))
    fixed, yaw_left = _micro_adjust((nx, ny), goal_yaw, reach=config.MICRO_FALLBACK)
    if fixed is None or fixed >= dist - 0.005:
        return None
    reason = ("规划器算不出轨迹，已用底盘直接挪过去" if fixed > config.ARRIVE_XY
              else "已用底盘微调补位")
    # 和 _finish 同一把尺子：没进位置容差就不许说"已到点"，
    # 否则会看到"已到点（误差 42cm，规划器算不出轨迹…）"这种自相矛盾的提示。
    _arrive["note"] = "%s（%s，%s）" % (
        "已到点" if fixed <= config.ARRIVE_XY else "没到点",
        _resid_text(fixed, yaw_left), reason)
    _arrive["at"] = time.time()
    # 这条路径不走 _start_arrive_watch，得自己写结构化结果，否则上游查不到终态。
    # gen 也要自己推进：保持单调，否则下一单会读到这一单的旧结果。
    _arrive["gen"] += 1
    _arrive["result"] = {
        "gen": int(_arrive["gen"]),
        "point_id": None,
        "name": "",
        "ok": bool(fixed <= config.ARRIVE_XY),
        "dist_m": round(float(fixed), 4),
        "yaw_err_rad": None if yaw_left is None else round(float(yaw_left), 4),
        "reason": str(reason),
    }
    _trace("goto fallback done dist=%.3f -> %.3f yaw=%s" % (dist, fixed, yaw_left))
    return {
        "id": 0,
        "move": "nav",
        "dist": fixed,
        "send": [float(nx), float(ny)],
        "tag": "micro",
        # 前端据此决定说"已到点"还是"没到点"：够不着时这里返回的 dist
        # 会比 ARRIVE_XY 大，不能一律报成到了。
        "ok": bool(fixed <= config.ARRIVE_XY),
        "arrive_xy": config.ARRIVE_XY,
        "yaw_left": None if yaw_left is None else round(yaw_left, 3),
        "clearance": None if clear is None else round(clear, 2),
    }


_BLOCK_TEXT = ("no valid path", "control sequence", "goal occupied",
               "collision", "blocked", "obstacle")

# 后台重试的状态（见 motion/navigation._retry_send_dead）。gen 一变就让在跑的
# 线程自己退出：手动停车、去别的点、或者到点监控接管，都不能让旧线程把车拽起来。
_retry = state._retry


def _looks_blocked(msg, state_code, reason=""):
    """这次失败像"被挡"（会自己好），还是像"这个点根本进不去"？

    现场 2026-11-03 11:01 的日志：
        goto after ... task_state=2 msg=No valid path could be found
    人还站在 0.7m 外那条回到点 1 的路上。厂家规划器报 No valid path 之后
    BT 重试 5 次就把任务判失败（state=8/9），人走开车也不会再动 —— 只能人
    手动再点一次，但点的时候人还在那儿，于是又立刻失败。

    这类失败都值得等一等重试；"点贴墙"那种重试也没用，但重试最多 12 次
    × 3s 就停，代价可控，而且诊断信息会同时告诉用户原因（见 point_check）。
    """
    low = str(msg or "").lower()
    if any(needle in low for needle in _BLOCK_TEXT):
        return True
    if "没起来" in str(reason or ""):
        # req 被拒（上一个任务没清干净 / GDK 忙）：也是等一会儿再发的事。
        return True
    return int(state_code or 0) in (7, 8)


def _retry_send_dead(map_id, point_id, name, send, goal_yaw, resend, why):
    """规划器这次没算出路：后台每 RESUME_WAIT_S 秒再发同一个点。

    **必须放后台**：work op=goto 全程拿着 state._lock，在请求线程里 sleep 会把
    /api/state 一起卡住（网页转圈、按钮点不动）。这里只在发送那一刻拿锁。

    成功后立刻交给到点监控（到点监控自己也会续跑），失败就继续等下一轮。
    """
    if not (config.RESUME_ON_BLOCK and resend is not None):
        return False
    _retry["gen"] += 1
    gen = _retry["gen"]
    _retry["tries"] = 0
    _retry["why"] = why
    _retry["done"] = False

    def run():
        # done 一定要在**每一条**退出路径上置位：nav 的适配器靠它判终态，
        # 漏了就会让上游一直等到 timeout_sec。
        try:
            _retry_loop(gen, map_id, point_id, name, send, goal_yaw, resend)
        finally:
            if gen == _retry["gen"]:
                _retry["done"] = True

    threading.Thread(target=run, daemon=True).start()
    return True


def _retry_loop(gen, map_id, point_id, name, send, goal_yaw, resend):
    begin = time.time()
    # 重发间隔递增退避。固定 3 秒硬发会不断打断厂家规划器：它刚算出一小段、
    # 车挪三四十厘米，就被下一次重发清掉状态重新规划 —— 现场看到的就是
    # "一停一停"（实测 18:12:23~18:13:10 连发 9 次，车只挪了 0.38m）。
    still = 0               # 连续几次重发之间车几乎没动
    last_xy = None
    while gen == _retry["gen"]:
        wait = float(config.RESUME_WAIT_S) * (1.0 + 0.6 * _retry["tries"])
        time.sleep(min(wait, 15.0))              # 锁外等，别卡 /api/state
        if gen != _retry["gen"]:
            return
        if _retry["tries"] >= config.RESUME_MAX_TRIES:
            _retry["why"] = "重试 %d 次仍进不去" % _retry["tries"]
            _arrive["note"] = ("点 %s 一直进不去（%s），已停止重试"
                               % (name or point_id, _retry["why"]))
            _trace("retry give up point=%s tries=%d why=%s"
                   % (point_id, _retry["tries"], _retry["why"]))
            return
        if time.time() - begin >= config.RESUME_BUDGET_S:
            _arrive["note"] = "点 %s 被挡住超过 %.0fs，已停止重试" % (
                name or point_id, config.RESUME_BUDGET_S)
            _trace("retry budget out point=%s" % point_id)
            return
        # 车头近处有东西：这一轮直接跳过，且**不消耗次数**。
        # 重发会清掉厂家的避障停车状态，等于闭着眼睛再冲一次（撞人的直接原因）。
        # 人走开、前雷达报通畅了，下一轮自然就发得出去。
        _blocked_now, _why = guard.blocked()
        if _blocked_now:
            _arrive["note"] = "前方有人/障碍（%s），先等它走开再重发" % _why
            _trace("retry hold point=%s %s" % (point_id, _why))
            continue
        with state._lock:
            if not state._ready or _teleop["enabled"]:
                return
            try:
                if int(state._maps.get_curr_map().id) != int(map_id):
                    _trace("retry stop point=%s 地图已切换" % point_id)
                    return
            except Exception:
                return
            loc = _loc()
            if not loc.get("ok") or int(loc.get("confidence") or 0) <= 0:
                _arrive["note"] = "点 %s 重试中断：定位掉了" % (name or point_id)
                return
            clear = _clearance(int(map_id), send[0], send[1])
            if clear is not None and clear < config.MICRO_CLEAR_MIN:
                # 点贴在障碍上：等多久都不会变，别白耗 36 秒。
                _retry["why"] = "点离障碍仅 %.0fcm，进不去" % (clear * 100)
                _arrive["note"] = "点 %s %s，已停止重试" % (
                    name or point_id, _retry["why"])
                _trace("retry stop point=%s clearance=%.2f" % (point_id, clear))
                return
            live = _curr_pose_cached() or {}
            if live and math.hypot(float(live.get("x") or 0) - send[0],
                                   float(live.get("y") or 0) - send[1]) <= config.RESUME_MIN_DIST:
                # 车已经在点旁边了（可能上一轮成功了却没读到状态）。
                _start_arrive_watch(send, send, point_id, name, int(map_id), goal_yaw,
                                    resend=resend)
                return
            # 连着几次重发车都没动，说明不是"有人临时挡着"，而是这张图上
            # 这条路径本来就不可达（点位贴障碍 / 走廊被膨胀堵死 / 起点被判在障碍里）。
            # 再发只会让车一直一停一停，直接停手并说清楚。
            if live and live.get("x") is not None:
                xy = (float(live["x"]), float(live["y"]))
                if last_xy and math.hypot(xy[0] - last_xy[0], xy[1] - last_xy[1]) < 0.05:
                    still += 1
                else:
                    still = 0
                last_xy = xy
                if still >= 3:
                    original = _retry.get("why")
                    _retry["why"] = "路径不可达"
                    _arrive["note"] = (
                        "点 %s 在图上到不了：连发 %d 次车都没动，先退开半米再点，"
                        "或换个空地重新打点" % (name or point_id, still + 1))
                    _trace("retry give up point=%s reason=no-move still=%d why=%s"
                           % (point_id, still, original))
                    return
            try:
                resend()
            except Exception as exc:
                _trace("retry send fail point=%s err=%s" % (point_id, exc))
                _retry["tries"] += 1
                continue
            _retry["tries"] += 1
            _trace("retry send #%d point=%s dist=%s why=%s" % (
                _retry["tries"], point_id,
                None if not live else round(math.hypot(
                    float(live.get("x") or 0) - send[0],
                    float(live.get("y") or 0) - send[1]), 3),
                _retry["why"]))
            _arrive["note"] = "路径被挡，后台重试中（第 %d 次）" % _retry["tries"]
        # 看它有没有真的跑起来。轮询在锁外，别挡 /api/state。
        running = False
        for _ in range(24):        # 6s
            time.sleep(0.25)
            if gen != _retry["gen"]:
                return
            with state._lock:
                task = _task()
            if task.get("stale"):
                continue
            if (int(task.get("type") or 0) == 1
                    and int(task.get("state") or 0) in (1, 2, 3, 4, 5, 6)):
                running = True
                break
        if running:
            _trace("retry ok point=%s tries=%d，交给到点监控" % (point_id, _retry["tries"]))
            _start_arrive_watch(send, send, point_id, name, int(map_id), goal_yaw,
                                resend=resend)
            return


def _stop_retry(reason):
    """停掉后台重试（用户手动停车/去别的点时必须调，否则会把车重新拽起来）。"""
    if _retry["gen"]:
        _retry["gen"] += 1
        # 被停掉的那条线程的 finally 里 gen 已经对不上，不会置位，这里补上。
        _retry["done"] = True
        if reason:
            _trace("retry stop %s" % reason)


def _start_arrive_watch(page_goal, send_goal, point_id, name, map_id=None, goal_yaw=None,
                        resend=None):
    """到点监控：官方控制器停下后若还差几厘米/几度，自己闭环补位（见 _micro_adjust）。

    resend：可选的"重发同一个目标"回调。被动态障碍（人）堵死时厂家 BT 重试几次
    就把任务判失败，人走开后车不会自己继续。有它就由这里等一等再重发（见 resume 配置）。
    """
    _stop_retry("新的到点监控接管")
    _arrive["gen"] += 1
    gen = _arrive["gen"]
    _arrive["goal"] = [float(page_goal[0]), float(page_goal[1])]
    _arrive["note"] = ""
    goal = (float(page_goal[0]), float(page_goal[1]))
    send = (float(send_goal[0]), float(send_goal[1]))

    def _finish(dist, reason, settle=False):
        _trace("arrive finish point=%s dist=%.3f settle=%s reason=%s"
               % (point_id, dist, settle, reason), history=False)
        try:
            cur = state._pnc.get_task_state()
            if int(getattr(cur, "type", 0) or 0) == 1 and int(getattr(cur, "state", 0) or 0) in (1, 2, 3, 4, 5, 6):
                _safe_cancel(cur)
        except Exception as exc:
            _trace("arrive cancel fail point=%s err=%s" % (point_id, exc))
        # 只剩几十厘米时自己补一下：normal_navi 的到点容差是 5cm，
        # MPPI 又在终点附近收敛不了，不补就永远差这几厘米。
        # 补的时候连航向一起对，否则车"到位但斜着"，看起来就像没到。
        yaw_left = None
        if not settle:
            pass
        elif not state._micro["on"]:
            # 开关关着：明确说"没补"，不然用户看着"差 8cm 已到点"会以为程序出错。
            reason += "；二次微调已关闭，没补位"
        elif (dist > config.ARRIVE_XY
                or (goal_yaw is not None and not _yaw_ok(goal_yaw))):
            if dist > config.MICRO_FALLBACK:
                reason += "；差 %.0fcm 太远，补不了" % (dist * 100)
            else:
                clear = _clearance(map_id, goal[0], goal[1]) if map_id is not None else None
                if clear is not None and clear < config.MICRO_CLEAR_MIN:
                    # 点本身贴着障碍，车身放不下，补位只会蹭墙。
                    reason += "；点离障碍仅 %.0fcm，补不了" % (clear * 100)
                else:
                    fixed, yaw_left = _micro_adjust(goal, goal_yaw, reach=config.MICRO_FALLBACK)
                    if fixed is None:
                        reason += "，微调没做"
                    else:
                        moved_better = fixed < dist - 0.005
                        yaw_fixed = (yaw_left is not None
                                     and abs(yaw_left) <= config.MICRO_YAW_TOL)
                        if moved_better or yaw_fixed:
                            _trace("arrive micro fixed point=%s %.3f -> %.3f yaw=%s" % (
                                point_id, dist, fixed, yaw_left))
                            dist = min(dist, fixed)
                            reason = "已用底盘微调补位"
                        else:
                            reason += "，微调没改善"
        # ok 判据和微调里 _done() 一致：位置进容差，且（有目标航向时）航向也进容差。
        arrived = bool(dist <= config.ARRIVE_XY
                       and (yaw_left is None or abs(yaw_left) <= config.MICRO_YAW_TOL))
        # 文案必须跟着 arrived 走。以前不看残差一律写"已到点"，现场就会看到
        # "已到点 home（误差 64cm，重发目标失败：NormalNavi failed）"——
        # 车明明还差大半米，界面却说到了，看着像程序在骗人。
        note = "%s %s（%s，%s）" % ("已到点" if arrived else "没到点",
                                   name or ("点 " + str(point_id)),
                                   _resid_text(dist, yaw_left), reason)
        _arrive["note"] = note
        _arrive["at"] = time.time()
        _arrive["goal"] = None
        # 结构化结果：给上游接口用，别让调用方去解析上面那句中文。
        _arrive["result"] = {
            "gen": gen,
            "point_id": int(point_id) if str(point_id).lstrip("-").isdigit() else point_id,
            "name": str(name or ""),
            "ok": arrived,
            "dist_m": round(float(dist), 4),
            "yaw_err_rad": None if yaw_left is None else round(float(yaw_left), 4),
            "reason": str(reason),
        }
        _trace("arrive auto-stop point=%s name=%s dist=%.3f yaw=%s reason=%s" % (
            point_id, name, dist, yaw_left, reason))
        return True

    def _live_dist():
        """当前离目标多远。拿不到位姿就返回 None（不要当成 0 或瞎猜）。"""
        live = _curr_pose_cached()
        if live:
            rx, ry = float(live["x"]), float(live["y"])
        else:
            sample = _fresh_odom()
            rx, ry = _robot_xy(sample)[:2]
            if rx is None:
                return None
        return min(math.hypot(rx - goal[0], ry - goal[1]),
                   math.hypot(rx - send[0], ry - send[1]))

    def run():
        min_dist = None
        anchor_xy = None        # 上次"有进展"时的位置，累计位移的锚点
        anchor_yaw = None       # 上次"有进展"时的航向
        best_at = time.time()
        begin = time.time()
        tick = [begin]
        seen_running = False
        job = None              # (dist, reason, settle)：锁外做补位，别卡住 /api/state
        tries = 0               # 已经重发过几次（见 config.RESUME_*）
        blocked_since = None    # 第一次被挡住的时间，用来算续跑总预算

        def _resume_ok(dist):
            """还值得把同一个点重发一次吗？（判据在 motion/resume.py，有单测）"""
            if resend is None:
                return False
            return resume_allowed(dist, tries, blocked_since)

        while gen == _arrive["gen"]:
            time.sleep(0.08)
            resume_why = None
            with state._lock:
                if not state._ready or gen != _arrive["gen"]:
                    return
                task = _task()
                if task.get("stale"):
                    # 这一拍 GDK 没读到，别据此判断任务结束（见 frames._task）。
                    continue
                state_code = int(task.get("state") or 0)
                typ = int(task.get("type") or 0)
                msg = str(task.get("message") or "")
                running = typ == 1 and state_code in (1, 2, 3, 4, 5, 6)

                if not running:
                    if not (seen_running and min_dist is not None):
                        # 刚发出时任务可能还是 IDLE，别当成"已结束"直接收工。
                        if time.time() - begin > 6.0:
                            _trace("arrive watch give up point=%s (task never ran)" % point_id)
                            return
                        continue
                    # 厂家任务结束了，但"结束"不等于"到了"：被人堵死也是直接判失败，
                    # 所以先看还差多远，离得远就等一会儿重发（见 config.RESUME_*）。
                    ended = _live_dist()
                    ended = min_dist if ended is None else ended
                    if _resume_ok(ended):
                        resume_why = "任务已结束（差 %.2fm）" % ended
                    else:
                        reason = ("官方到位" if min_dist <= config.ARRIVE_XY
                                  else "官方控制器已结束")
                        if tries:
                            reason += "（续跑 %d 次）" % tries
                            if (blocked_since is not None
                                    and time.time() - blocked_since >= config.RESUME_BUDGET_S):
                                reason += "；被挡住超时放弃"
                        job = (min_dist, reason, True)
                        break
                else:
                    seen_running = True
                    # 位姿优先用官方 get_curr_pose（和网页显示同一套），odom 只兜底。
                    # 以前一律先要 odom，odom 桥被 GDK 抢到断流时这里就 continue，
                    # "采样不到"被当成"没进展"：6s 后误判卡住，在还剩 34cm 处取消导航
                    # （实测 21:53:29：dist=0.340 best=0.339 停了 6.0s，车其实还在走）。
                    live = _curr_pose_cached()
                    rx = None
                    if live:
                        rx, ry = float(live["x"]), float(live["y"])
                    else:
                        sample = _fresh_odom()
                        rx, ry = _robot_xy(sample)[:2]
                    if rx is None:
                        best_at = time.time()   # 拿不到位姿不算"没靠近"
                        continue
                    now = time.time()
                    dist = math.hypot(rx - goal[0], ry - goal[1])
                    dist = min(dist, math.hypot(rx - send[0], ry - send[1]))
                    # 进展判据：距离变近 **或** 相对"上次有进展的位置"挪了 ≥3cm
                    # **或** 转了不少。三选一都算有进展。
                    #
                    # 用累计位移而不是单拍位移：单拍阈值 7mm 会被位姿抖动吃掉
                    # （位姿本身抖动就有几毫米），抖动一旦每拍都超过阈值，就会被
                    # 一直判成"还在动"，微调永远不触发、车永远杵在那儿。
                    # 累计位移以"上次有进展时"的位姿为锚点，抖动抖动不到 3cm
                    # 就不会误更新锚点，判据既灵敏又不会被噪声骗。
                    moved = 0.0 if anchor_xy is None else math.hypot(rx - anchor_xy[0], ry - anchor_xy[1])
                    turn = 0.0
                    if live and anchor_yaw is not None:
                        turn = abs(_wrap(float(live["yaw"]) - anchor_yaw))
                    closer = min_dist is None or dist < min_dist - 0.01
                    if closer or moved >= 0.02 or turn >= 0.10 or dist <= config.ARRIVE_XY:
                        # 有进展：推进锚点并重置倒计时，让官方把末端对齐走完。
                        best_at = now
                        anchor_xy = (rx, ry)
                        if live:
                            anchor_yaw = float(live["yaw"])
                        if min_dist is None or dist < min_dist:
                            min_dist = dist
                    if now - tick[0] >= 1.0:
                        tick[0] = now
                        _trace("arrive watch point=%s dist=%.3f best=%.3f moved=%.3f turn=%.2f 停了%.1fs pos=%.3f,%.3f"
                               % (point_id, dist, min_dist, moved, turn, now - best_at, rx, ry),
                               history=False)
                    # 只兜底真卡住的情况，别抢官方的末端对齐。
                    stuck = None
                    if now - begin > 2.0 and (
                        "control sequence" in msg or "goal occupied" in msg
                        or "No valid path" in msg
                    ):
                        stuck = "控制器算不出轨迹"
                    elif now - best_at >= config.ARRIVE_PROGRESS_S:
                        stuck = "%.0fs 没靠近也没动" % (now - best_at)
                    elif now - begin >= config.ARRIVE_TIMEOUT_S:
                        stuck = "到点超时"
                    if stuck:
                        # 离目标还远：先当成"被挡住"，等一会儿重发（人可能只是路过）。
                        # 已经很近：别重发（会把车重新拽起来跑），交给微调补位。
                        if _resume_ok(min_dist if min_dist is not None else dist):
                            # **任务还在跑的时候必须先取消再重发**。MPPI 报
                            # No valid path 时 BT 内部仍在重试，task 还是 RUNNING，
                            # 这时直接 normal_navi 会被 GDK 拒成 NormalNavi failed
                            # （现场 2026-11-03 20:18:19 / 20:19:12 两次都是这样，
                            # 续跑一次都没真正发出去）。cancel 只是发一条请求、不阻塞，
                            # 可以留在锁里；真正的等待是下面对 RESUME_WAIT_S 的 sleep，
                            # 那段在锁外，不会卡住 /api/state。
                            try:
                                cur = state._pnc.get_task_state()
                                if (int(getattr(cur, "type", 0) or 0) == 1
                                        and int(getattr(cur, "state", 0) or 0) in (1, 2, 3, 4, 5, 6)):
                                    _safe_cancel(cur)
                            except Exception as exc:
                                _trace("arrive stuck cancel fail point=%s err=%s"
                                       % (point_id, exc))
                            resume_why = "%s（差 %.2fm）" % (stuck, dist)
                        else:
                            _trace("arrive still point=%s dist=%.3f best=%.3f moved=%.3f 停了%.1fs"
                                   % (point_id, dist, min_dist, moved, now - best_at), history=False)
                            # 续跑关着的时候不会补位，就别再写"停下补位"骗人：
                            # 实际行为就是停在原地等人来处理。
                            job = (min_dist,
                                   stuck + ("，停下补位" if config.RESUME_ON_BLOCK
                                            else "，车已停在原地（未重发）"),
                                   True)
                            break
            if resume_why:
                if blocked_since is None:
                    blocked_since = time.time()
                # **重发前的最后一道闸。**
                # 重发会把厂家的避障停车状态整个清掉，而重发之后"能不能看见人"
                # 只剩 freespace 点云（1.0m 内丢人）和厂家 pedestrian critic
                # （BT 用的 MPPIController/omni.yaml 里压根没有这个 critic）。
                # 2026-11-03 现场那次"停下 → 二次执行 → 直接撞过去"就发生在这里。
                # 被挡住时既不重发、也不计次数，让车保持停着等人走开。
                _blocked_now, _why = guard.blocked()
                if _blocked_now:
                    if time.time() - blocked_since >= config.RESUME_BUDGET_S:
                        _trace("arrive wait give up point=%s %s waited=%.0fs"
                               % (point_id, _why, time.time() - blocked_since))
                        job = (min_dist, "前方一直有障碍（%s），车已保持停止" % _why, False)
                        break
                    _arrive["note"] = ("前方有障碍（%s），车保持停止，等它离开后自动继续"
                                       % _why)
                    _trace("arrive wait point=%s %s waited=%.0fs msg=%s"
                           % (point_id, _why, time.time() - blocked_since, msg[:50]))
                    best_at = time.time()      # 等待不算"没进展"，别让 ARRIVE_PROGRESS_S 抢跑
                    time.sleep(0.2)
                    continue
                tries += 1
                _arrive["note"] = ("第 %d 次被挡住：%s，%.0fs 后自动重试"
                                   % (tries, resume_why, config.RESUME_WAIT_S))
                _trace("arrive resume #%d point=%s %s waited=%.0fs msg=%s"
                       % (tries, point_id, resume_why,
                          time.time() - blocked_since, msg[:60]))
                # 等障碍离开再重发。**必须在锁外等**：/api/state 每 80ms 要拿这把锁，
                # 在锁里 sleep 3s 网页会整个卡住。
                deadline = time.time() + float(config.RESUME_WAIT_S)
                while time.time() < deadline and gen == _arrive["gen"]:
                    time.sleep(0.1)
                if gen != _arrive["gen"]:
                    return
                try:
                    with state._lock:
                        resend()
                except Exception as exc:
                    # 单次重发失败**不能直接收工**：次数和总预算已经由
                    # `_resume_ok`（RESUME_MAX_TRIES / RESUME_BUDGET_S）兜住了，
                    # 这里 break 就等于"被挡一次就放弃"，还会被 _finish 报成
                    # "已到点（差 64cm）"。现场 20:18 / 20:19 两次都是这样断掉的。
                    _trace("arrive resume send fail point=%s try=%d err=%s"
                           % (point_id, tries, exc))
                    _arrive["note"] = ("第 %d 次重发失败（%s），%.0fs 后再试"
                                       % (tries, exc, config.RESUME_WAIT_S))
                    best_at = time.time()
                    anchor_xy = None
                    anchor_yaw = None
                    seen_running = False
                    continue
                # 重新起跑：位姿锚点和"没进展"计时都要清零，否则刚重发就被判卡住。
                best_at = time.time()
                anchor_xy = None
                anchor_yaw = None
                seen_running = False
                _arrive["note"] = "已重发目标（第 %d 次），继续前往" % tries
                continue
        if job is not None and gen == _arrive["gen"]:
            _finish(*job)

    threading.Thread(target=run, daemon=True).start()


def arrive_state():
    note = _arrive.get("note") or ""
    watching = bool(_arrive.get("goal"))
    return {
        "ok": True,
        "xy": config.ARRIVE_XY,
        "watching": watching,
        "note": note,
        "at": float(_arrive.get("at") or 0),
        "result": _arrive.get("result"),
    }


# ---------------------------------------------------------------- 去不了的时候，为什么
def point_check(map_id, point_id):
    """只读诊断：这个点现在能不能开过去，不能的话是哪一环挡着。

    现场最常见的两种"发导航没反应"，光看错误码分不清：

      1. **路上有人**：规划器报 No valid path，人走开就好 → 该自动重试。
      2. **点本身就进不去**：点贴墙（离障碍 < 膨胀半径），规划器永远算不出
         进得去的路径 → 重试一万次也没用，只能挪点或改膨胀。

    这里的判据只用静态栅格（拿得到、便宜）：点/车所在格的空地分数 + 离最近
    障碍的距离，再和当前膨胀半径比。**不碰底盘、不发任何任务。**
    """
    from . import avoid  # 只在诊断时读一次配置，别拖慢 /api/state

    info = state._maps.get_map(int(map_id))
    guide = next((item for item in info.guide_pts if int(item.id) == int(point_id)), None)
    if guide is None:
        raise RuntimeError("这张图上没有这个点")
    gx = float(guide.pt.position.x)
    gy = float(guide.pt.position.y)
    rx, ry, _ = _robot_xy()
    clear_goal = _clearance(int(map_id), gx, gy)
    clear_robot = _clearance(int(map_id), rx, ry) if rx is not None else None
    # 这里原来写的是 `avoid.status()` —— **那个函数不存在**（真名 avoid_status），
    # 抛 AttributeError 被下面 except 吞掉，inflation 就恒为 0，于是所有和膨胀半径
    # 有关的判断全部静默跳过。现场表现就是两套报告互相打脸：
    #   goto 失败说"这个点离障碍只有 15cm"，point_check 却说"点本身没问题"。
    # （2026-11-04 现场，用户直接指出"报告日志都不是一个"。）
    try:
        st = avoid.avoid_status() or {}
        inflation = float(st.get("radius") or 0)
    except Exception:
        inflation = 0.0
    # 车自己的碰撞球半径：这是判断"起步就在碰撞里"的尺子，不是膨胀半径。
    # 用厂家实测的 0.522m（body_status 的 measured/effective），比拍脑袋的
    # inflation*0.5 靠谱得多 —— MPPI 采样从当前位姿出发，只要这个位姿判碰撞，
    # 所有轨迹全废，报的就是 `No valid control sequence found`。
    body_r = None
    try:
        body = avoid.body_status() or {}
        body_r = body.get("effective") or body.get("measured")
        body_r = float(body_r) if body_r else None
    except Exception:
        body_r = None

    reasons = []
    if _free_score(int(map_id), gx, gy) == 0:
        reasons.append("点落在静态地图的障碍/越界格里")
    if clear_goal is not None and inflation and clear_goal < inflation:
        # 膨胀层把这一格涂成高代价，规划器不会把终点放在这里。
        reasons.append("点离障碍仅 %.2fm，小于膨胀半径 %.2fm，规划器进不去"
                       % (clear_goal, inflation))
    if rx is not None and _free_score(int(map_id), rx, ry) == 0:
        reasons.append("车自己落在障碍格里（位姿和地图对不上）→ 先重定位")
    if clear_robot is not None and body_r and clear_robot < body_r:
        reasons.append("车离障碍只有 %.2fm，小于车体碰撞球 %.2fm → 起步就在碰撞里，"
                       "局部控制器怎么采样都是撞，先挪开车" % (clear_robot, body_r))

    dist = None
    if rx is not None:
        dist = round(math.hypot(float(rx) - gx, float(ry) - gy), 3)
    return {
        "ok": True,
        "point_id": int(point_id),
        "goal": [round(gx, 3), round(gy, 3)],
        "robot": None if rx is None else [round(float(rx), 3), round(float(ry), 3)],
        "clearance_goal": None if clear_goal is None else round(clear_goal, 3),
        "clearance_robot": None if clear_robot is None else round(clear_robot, 3),
        "inflation_radius": inflation or None,
        "free_goal": _free_score(int(map_id), gx, gy),
        "blocked_by_geometry": bool(reasons),
        "reason": "；".join(reasons) or "点本身没问题，失败多半是路径被动态障碍挡住",
        "dist": dist,
    }
