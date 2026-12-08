"""底盘避障开关（改厂家 yaml 参数 + 重启导航进程）。

GDK 没有任何"关避障"的接口，Pnc 只有 get_task_state / normal_navi /
relative_move / move_chassis / request_chassis_control / cancel_task。
想验证"算不出可行轨迹"是不是避障引起的，只能改导航节点的配置：

  point_cloud_layer.enabled            实时激光障碍层（唯一的动态避障来源）
  inflation_layer.inflation_radius     障碍周围的高代价半径，官方 0.85m（车身才 0.77×0.59）
  inflation_layer.inflate_unknown      地图外/未探索格子当成障碍再膨胀 —— 靠边点位失败的真凶
  mppi_dynamic_obstacles_critic        对动态障碍的惩罚（生效文件是 mppi_controller_omni.yaml）

这些参数只在导航进程启动时读一次，所以改完要重启导航进程。
**不需要重启整机**：导航是 launcher 管的子进程（app 名 pnc），杀掉之后
launcher 会在 2~4s 内自动拉起来（实测 3.3s，pid 变了）。
实测重启后 slam 状态和定位都保住（slam=2、confidence=80、pose 直接从 curr 出），
不用重新定位；万一掉了页面会提示，重定位一次即可。

原件备份成 *.orig，mode=on 就整体还原。
"""
import os
import re
import subprocess
import threading
import time

from .. import config

from ..base import state
from ..base.trace import _trace

PARAMS = "/home/agi/app/bin/navigation/share/bringup/params/common"
# 五个 costmap 全都得改，少一个就等于没关（都是谁在用，见各自注释）：
#   costmap.yaml         MPPI CostCritic（map_type: 0，原始地图）
#   filtered_costmap.yaml 规划器 A* / goal critic（map_type: 1）
#   static_costmap.yaml   全局规划器（planner_server.yaml:94）+ 0.85 膨胀
#   local_costmap.yaml    局部规划器（planner_server.yaml:104）
#   target_costmap.yaml   目标规划（planner_server.yaml:114）+ 0.85 膨胀
COSTMAPS = ["costmap.yaml", "filtered_costmap.yaml", "static_costmap.yaml",
            "local_costmap.yaml", "target_costmap.yaml"]
# 真正被 controller_server 加载的是 *_omni*（controller_server.yaml:126），
# mppi_controller.yaml / _3d.yaml 是注释掉的，改它们没用。
MPPIS = ["mppi_controller.yaml", "mppi_controller_3d.yaml",
         "mppi_controller_omni.yaml", "mppi_controller_omni_box.yaml",
         "mppi_controller_to_free.yaml", "mppi_controller_3d_huatian.yaml",
         "mppi_controller_exploration.yaml"]

MODES = ("on", "soft", "off")

# /api/state 每次轮询都会问一遍，读 5 个文件太浪费，缓存 2s（改完会主动清）。
_cache = {"at": 0.0, "value": None}

# 重启导航的进度。**改完立刻回 HTTP，重启丢到后台线程**：
# 同步做的代价（实测 2026-11-03）：sudo kill + 等 launcher 拉起来 + 探句柄，
# 最长 25s；这段时间 :8877 的所有请求都排在它后面，网页只会显示"正在重连"，
# 用户以为程序卡死了。现在请求立刻返回，进度从这里读，前端照实显示在等什么。
_restart = {
    "busy": False, "op": "", "stage": "", "stage_at": 0.0,
    "started": 0.0, "finished": 0.0, "result": None, "again": False,
}
_restart_lock = threading.Lock()


def _stage(text):
    with _restart_lock:
        _restart["stage"] = text
        _restart["stage_at"] = time.time()


def restart_state():
    """重启进度快照。busy=True 时 elapsed 是已经等了多久（秒）。"""
    with _restart_lock:
        snap = dict(_restart)
    snap["elapsed"] = round(time.time() - snap["started"], 1) if snap["started"] else 0.0
    if snap["busy"] and snap["stage_at"]:
        snap["stage_elapsed"] = round(time.time() - snap["stage_at"], 1)
    return snap


def schedule_restart(op="", reason=""):
    """把重启导航丢后台，立刻返回。

    已经有重启在跑时不叠加，只挂一个 `again` 标记：那一次跑完会再重启一次。
    直接回"busy"会让刚改的配置没人读（kill 已经发过了，进程不会为它再起一次）。
    """
    with _restart_lock:
        if _restart["busy"]:
            _restart["again"] = True
            return {"ok": True, "background": True, "queued": True,
                    "note": "上一次重启还没结束，这次改动会在它之后自动再重启一次"}
        _restart.update(busy=True, op=op or "restart", stage="准备重启导航…",
                        stage_at=time.time(), started=time.time(),
                        finished=0.0, result=None, again=False)

    # 一进后台重启就把 watchdog 压住，别让轮询的 GetTaskState 失败叠一次 self-restart。
    try:
        from .chassis import suppress_task_watchdog
        suppress_task_watchdog(30.0, "schedule_restart %s" % (op or "restart"))
    except Exception:
        pass

    def _go():
        while True:
            try:
                res = _restart_pnc()
            except Exception as exc:                  # 线程里不能裸抛
                res = {"ok": False, "error": "重启异常: %s" % exc}
            with _restart_lock:
                _restart.update(result=res,
                                stage=("导航已重启，控制台即将自重启…"
                                       if res.get("ok") else "重启失败"))
                again = _restart.pop("again", False)
                if not again:
                    _restart.update(busy=False, finished=time.time())
                    break
                _restart.update(busy=True, stage="配置又变了，再重启一次…",
                                stage_at=time.time(), again=False)
            _trace("avoid restart bg op=%s ok=%s %s"
                   % (op, res.get("ok"),
                      {k: res.get(k) for k in ("old", "new", "handle", "error")}))

    threading.Thread(target=_go, name="avoid-restart", daemon=True).start()
    return {"ok": True, "background": True, "started": True, "op": op or "restart"}


DEFAULT_RADIUS = 0.45
# off 就是要"能钻过去"，膨胀再小一点；soft 保留一点安全距离。
MODE_RADIUS = {"off": 0.30, "soft": DEFAULT_RADIUS, "on": 0.85}
# 两个"膨胀"的上下限。实测（见 body_status 注释）：
#   车体球半径 = 0.362 × factor  → factor 1.0 → 0.362m，1.4 → 0.506m（完全成正比）
# 所以 factor 1.0 是厂家下限，也是"球 = 实际几何"的地板。
FACTOR_MIN, FACTOR_MAX = 1.0, 2.0
# 避障距离（costmap 的 inflation_radius）允许测到 0.25，但要注意：
# 实测车体球在 factor=1.0 时是 0.362m，**低于它就没收益了**，因为碰撞球接管成
# 新的约束。留 0.25 是为了让人自己验证这件事，不是推荐值。
RADIUS_MIN, RADIUS_MAX = 0.25, 1.20
# 除了 point_cloud_layer，还有两处会拦路，只关 point_cloud 等于没关干净：
#   filtered_costmap.dynamic_obstacles_layer  感知的动态障碍层（is_clearance=true，
#       在 layers 列表里一直生效，规划器 map_type:1 走的就是这张图）
#   mppi_prefer_forward_critic.cost_weight    100 的"偏好前进"权重，倒车几乎被判死，
#       所以"往车后面的点"永远算不出轨迹
DYNAMIC_LAYER_FILE = "filtered_costmap.yaml"
PREFER_FORWARD_WEIGHT = {"on": 100.0, "soft": 100.0, "off": 1.0}
# 车体碰撞模型在机型目录下（不是 common）。G2A 用 g02，日志里的
# "Link: base_link has a custom max_radius: 0.4" 就是从这里读的。
PARAMS_ROOT = os.path.dirname(PARAMS)
BODY_FILES = ["g02/robot_node.yaml"]

# ---- 3D 避障（末端对齐那一段）----
# 厂家 2026-11 的明确建议：stabilization_controller*.yaml 和
# mppi_controller_omni.yaml 里**所有** enable_3d 改 false。
# 它管到点最后那 1m：贴太近时 3D collision_checker 判碰撞，最多等
# collision_max_wait_time_ms（出厂 5s）才放弃，现场表现就是
# "靠近障碍就不动 / 旁边有根网线就走不动"。
STABILIZATIONS = ["stabilization_controller.yaml",
                  "stabilization_controller_odom.yaml",
                  "stabilization_controller_target.yaml"]
# 普通模式用的是 controller_id=MPPIController → mppi_controller_omni.yaml
# （见 bt_tree/navigation.xml）。这份里 enable_3d 是 6 空格缩进的 critic 参数，
# 顶层正则匹配不到，只改 stabilization 等于没关干净。
MPPI_3D = ["mppi_controller_omni.yaml"]
# 缩进与否都吃，但不碰 `# enable_3d` 这种注释行（# 不是空白字符）。
_3D_RE = re.compile(r"(?m)^(\s*enable_3d:\s*)(true|false)")
# 备份后缀故意不用 .nav_hmi.bak：那个名字是「到点容差还原」逻辑的入口，
# 用了会在下次启动被整文件还原 —— 改了没效果，还不报错。
BACKUP_3D = ".3d.bak"


def _set_nested(text, section, key, value):
    """改 `section:` 块里的 `key: value`（section 可以在任意缩进层级）。

    行尾注释要保留：厂家在这些值后面写了解释（`base_link: 1.4 # for about 16cm
    inflation`），冲掉就再也看不出原值是怎么来的了。
    """
    out, sec_indent = [], -1
    for line in text.splitlines(True):
        stripped = line.strip()
        indent = len(line) - len(line.lstrip())
        if sec_indent < 0:
            if stripped.rstrip(":") == section:
                sec_indent = indent
            out.append(line)
            continue
        if not stripped:
            out.append(line)
            continue
        if indent <= sec_indent:
            sec_indent = -1
            out.append(line)
            continue
        if stripped.startswith(key + ":"):
            comment = ""
            if "#" in stripped:
                comment = " " + stripped[stripped.index("#"):].rstrip("\n")
            out.append(" " * indent + "%s: %s%s\n" % (key, value, comment))
            continue
        out.append(line)
    return "".join(out)


def _path(name):
    # 机型目录的文件（如 g02/robot_node.yaml）在 params/ 下一层，
    # 带斜杠就走 PARAMS_ROOT，其余照旧走 common。
    if "/" in name:
        return os.path.join(PARAMS_ROOT, name)
    return os.path.join(PARAMS, name)


def _read(name):
    try:
        with open(_path(name)) as handle:
            return handle.read()
    except OSError:
        return None


def _write(name, text):
    with open(_path(name), "w") as handle:
        handle.write(text)


def _backup(name):
    """第一次改动前存原件；已有 .orig 就不再覆盖（那才是厂家原值）。"""
    src, orig = _path(name), _path(name) + ".orig"
    if os.path.exists(orig):
        return
    text = _read(name)
    if text is not None:
        with open(orig, "w") as handle:
            handle.write(text)


def _restore(name):
    orig = _path(name) + ".orig"
    if not os.path.exists(orig):
        return False
    with open(orig) as handle:
        text = handle.read()
    if _read(name) == text:
        return False
    _write(name, text)
    return True


def _layer_enabled(text, layer):
    """某个 layer 块里的 enabled（只看块内第一处）。"""
    lines = text.splitlines()
    inside = False
    for line in lines:
        stripped = line.strip()
        if not line.startswith((" ", "\t")) and stripped.rstrip(":").rstrip() == layer:
            inside = True
            continue
        if inside:
            if line and not line[0].isspace():
                return None
            if stripped.startswith("enabled:"):
                return stripped.split(":", 1)[1].strip() == "true"
    return None


def _set_layer(text, layer, on):
    lines = text.splitlines(True)
    out, inside = [], False
    for line in lines:
        stripped = line.strip()
        if not line.startswith((" ", "\t")) and stripped.rstrip(":").rstrip() == layer:
            inside = True
            out.append(line)
            continue
        if inside:
            if line and not line[0].isspace():
                inside = False
            elif stripped.startswith("enabled:"):
                indent = line[: len(line) - len(line.lstrip())]
                out.append("%senabled: %s\n" % (indent, "true" if on else "false"))
                continue
        out.append(line)
    return "".join(out)


def _inflation(text):
    match = re.search(r"(?m)^  inflation_radius:\s*([0-9.]+)", text)
    return float(match.group(1)) if match else None


def _set_inflation(text, value):
    return re.sub(r"(?m)^(  inflation_radius:\s*)[0-9.]+",
                  lambda m: m.group(1) + ("%.2f" % float(value)), text, count=1)


def _flag(text, key):
    match = re.search(r"(?m)^  %s:\s*(true|false)\s*$" % key, text)
    return None if match is None else match.group(1) == "true"


def _set_flag(text, key, value):
    return re.sub(r"(?m)^(  %s:\s*)(true|false)\s*$" % key,
                  lambda m: m.group(1) + ("true" if value else "false"), text)


def _nested(text, section, key):
    """读 `section:` 块里 `key: 数值`（忽略行尾注释）。"""
    out, sec_indent = None, -1
    for line in text.splitlines():
        stripped = line.strip()
        indent = len(line) - len(line.lstrip())
        if sec_indent < 0:
            if stripped.rstrip(":") == section:
                sec_indent = indent
            continue
        if not stripped:
            continue
        if indent <= sec_indent:
            break
        if stripped.startswith(key + ":"):
            value = stripped.split(":", 1)[1].split("#", 1)[0].strip()
            try:
                out = float(value)
            except ValueError:
                return None
            break
    return out


_sphere_warn = {"at": 0.0}


def _on_sphere(proto, _info):
    """收 /pnc/robot_sphere_set，记下**实测**的最大球半径。

    这是判断 inflation_factor 有没有生效的地面真相。实测（2026-10-30）：
        factor 1.0 → 最大球直径 0.7236m（半径 0.3618）
        factor 1.4 → 最大球直径 1.0130m（半径 0.5065）
    比值正好 1.400 —— inflation_factor 直接缩放碰撞球，确实是有效旋钮。
    """
    try:
        radii = [float(m.scale.x) / 2.0 for m in proto.markers
                 if float(m.scale.x) > 0.001]
    except Exception as exc:
        _trace("sphere bad %s" % exc)
        return
    # 导航刚重启时会推来一个未初始化的 scale（实测 radius 74.5m），不可能是车体球。
    # 不滤掉它，网页上"实际离墙多远"就变成 74m，比没有还误导人。
    big = [r for r in radii if r > 1.0]
    if big:
        radii = [r for r in radii if r <= 1.0]
        # 这条每秒会被触发好几次（底盘持续推同一帧），全打出来会把现场日志刷满，
        # 一分钟提示一次够了。
        now = time.time()
        if now - _sphere_warn["at"] > 60.0:
            _sphere_warn["at"] = now
            _trace("sphere ignore implausible r=%s" % [round(r, 2) for r in big[:3]], history=False)
    if radii:
        state._sphere.update(r=max(radii), n=len(radii), at=time.time())


def measured_sphere(max_age=30.0):
    """实测球半径；太久没收到就当没有（返回 0）。"""
    snap = state._sphere
    if not snap["r"] or time.time() - snap["at"] > max_age:
        return 0.0
    return float(snap["r"])


def body_status():
    """车体碰撞球参数，以及**实际生效**的半径。

    g02/robot_node.yaml 的真实结构（2026-11-02 逐行核对）：
      link_to_max_radius.base_link: 0.4          碰撞球半径**上限**
      morphic.polygon_footprint.inflation_factor: 1.05
      morphic.circle_set_footprint.inflation_factor: 1.05

    注意：**g02 上没有 link_to_inflation_factor 这个键**（其他机型有，值也不是 1.4）。
    所以网页那个"膨胀系数"滑块写进这个文件是空操作 —— 出厂就是 1.05、文件从没被改过
    （无 .orig 备份、mtime 是出厂时间）。真正常用的是它下面的 morphic 值，
    单独用 `morphic_factor` 报出来，前端据此显示真实值而不是空。
    """
    for name in BODY_FILES:
        text = _read(name)
        if text is None:
            continue
        radius = _nested(text, "link_to_max_radius", "base_link")
        factor = _nested(text, "link_to_inflation_factor", "base_link")
        default = _nested(text, "sphere_decomposition", "inflation_factor")
        measured = measured_sphere()
        return {
            "file": name,
            "max_radius": radius,
            "factor": factor,
            "default_factor": default,
            # 真正写在文件里的车体膨胀系数（g02 在 morphic 下，两个 footprint 各一份）
            "morphic_factor": _morphic_factor(text),
            "editable": factor is not None,
            "effective": measured or ((radius * factor) if (radius and factor) else None),
            "measured": measured,
            "spheres": int(state._sphere["n"]),
            "backup": os.path.exists(_path(name) + ".orig"),
        }
    return {"file": None, "max_radius": None, "factor": None,
            "default_factor": None, "morphic_factor": None, "editable": False,
            "effective": None, "measured": 0.0, "spheres": 0, "backup": False}


def _morphic_factor(text):
    """取 morphic 下第一个 inflation_factor（polygon footprint 那份）。没有就 None。"""
    match = re.search(r"(?m)^[ \t]+inflation_factor:[ \t]*([0-9.]+)", text or "")
    if not match:
        return None
    try:
        return float(match.group(1))
    except ValueError:
        return None


def avoid_status(ttl=2.0):
    now = time.time()
    # 重启进行中要实时读：缓存会让前端看到的 stage 停在 2s 前。
    if ttl and _cache["value"] and now - _cache["at"] < ttl and not _restart["busy"]:
        out = dict(_cache["value"])
        out["restart"] = restart_state()
        return out
    files = []
    for name in COSTMAPS:
        text = _read(name)
        if text is None:
            continue
        files.append({
            "file": name,
            "point_cloud": _layer_enabled(text, "point_cloud_layer"),
            "inflation": _inflation(text),
            "unknown": _flag(text, "inflate_unknown"),
            "backup": os.path.exists(_path(name) + ".orig"),
        })
    mode = None
    if files:
        # static_costmap 没有 point_cloud_layer，返回 None，不能参与"是否关掉"的判断。
        clouds = [item["point_cloud"] for item in files if item["point_cloud"] is not None]
        radius = [item["inflation"] for item in files if item["inflation"] is not None]
        if clouds and all(flag is True for flag in clouds) and radius and min(radius) >= 0.85:
            mode = "on"
        elif clouds and all(flag is False for flag in clouds):
            mode = "off"
        else:
            mode = "soft"
    # 另外两处拦路的东西：感知动态障碍层 + 偏好前进权重。
    dyn_text = _read(DYNAMIC_LAYER_FILE)
    dynamic_layer = None if dyn_text is None else _layer_listed(dyn_text, "dynamic_obstacles_layer")
    # 其余 costmap 里的 point_cloud_layer 是否真的从 layers 列表摘掉了
    listed = []
    for name in COSTMAPS:
        text = _read(name)
        if text is None:
            continue
        flag = _layer_listed(text, "point_cloud_layer")
        if flag is not None:
            listed.append(flag)
    laser_off = bool(listed) and not any(listed)
    forward_weight = None
    for name in ("mppi_controller_omni.yaml", "mppi_controller.yaml"):
        text = _read(name)
        if text is None:
            continue
        found = _critic_weight(text, "mppi_prefer_forward_critic")
        if found is not None:
            forward_weight = found
            break
    # 三处都关了才算 off：少一处就等于没关干净。
    if mode == "off" and (dynamic_layer is not False or not laser_off
                          or (forward_weight or 0) > 10):
        mode = "soft"
    value = {
        "ok": True,
        "mode": mode,
        "radius": min([item["inflation"] for item in files if item["inflation"] is not None] or [0]),
        "files": files,
        "dynamic_layer": dynamic_layer,
        "laser_off": laser_off,
        "prefer_forward": forward_weight,
        # 末端对齐的 3D 避障（靠近障碍不动/卡顿的那一环）
        "three_d": status_3d(),
        # 车体碰撞球：这才是"靠墙就判撞、提前停住原地蹭"的根因。
        # 生效半径 = max_radius × inflation_factor（原厂 0.4 × 1.4 = 0.56m）。
        "body": body_status(),
        # 重启进度：busy=True 时前端照实显示卡在哪一步，别自己猜"正在重连"。
        "restart": restart_state(),
        "restart_needed": True,
        "relocalize_needed": True,
        "note": "改完会自动重启导航进程（约 4s），不用重启整机；实测定位会保住，万一掉了就重新定位一次",
    }
    _cache.update(at=now, value=value)
    out = dict(value)
    out["restart"] = restart_state()
    return out


def _pnc_pids():
    try:
        out = subprocess.run(["pgrep", "-f", "quark_navigation --config"],
                             capture_output=True, text=True, timeout=5).stdout
    except (OSError, subprocess.SubprocessError):
        return []
    return [int(part) for part in out.split() if part.strip().isdigit()]


def _set_critic_enabled(text, critic, on):
    """改四个空格缩进的 critic 块里的 enabled（MPPI 的 critics 就这一层缩进）。"""
    lines = text.splitlines(True)
    out, inside = [], False
    for line in lines:
        stripped = line.strip()
        if line.startswith("    ") and not line.startswith("     ") and stripped.rstrip(":") == critic:
            inside = True
            out.append(line)
            continue
        if inside:
            if line.strip() and not line.startswith("     "):
                inside = False
            elif stripped.startswith("enabled:"):
                indent = line[: len(line) - len(line.lstrip())]
                out.append("%senabled: %s\n" % (indent, "true" if on else "false"))
                continue
        out.append(line)
    return "".join(out)


def _set_layer_listed(text, layer, on):
    """把 layers: 列表里的 `- <layer>` 注释掉 / 放开。

    光把块里的 `enabled` 改成 false 不够可靠：LayeredCostmap 是按 layers 列表
    逐个实例化的，列表里还在就会继续吃数据。要真关掉必须从列表里摘出去。
    """
    lines = text.splitlines(True)
    out, in_layers = [], False
    hit = False
    for line in lines:
        stripped = line.strip()
        if not line.startswith((" ", "\t")) and stripped.rstrip(":") == "layers":
            in_layers = True
            out.append(line)
            continue
        if in_layers:
            if line and not line[0].isspace():
                in_layers = False
            else:
                body = stripped.lstrip("#").strip()
                if body == "- " + layer:
                    indent = line[: len(line) - len(line.lstrip())]
                    if on:
                        out.append("%s- %s\n" % (indent, layer))
                    else:
                        out.append("%s# - %s\n" % (indent, layer))
                    hit = True
                    continue
        out.append(line)
    return "".join(out) if hit else text


def _layer_listed(text, layer):
    """layers: 列表里这个层启没启用：True=在列表里，False=被注释掉了，None=压根没列。"""
    in_layers = False
    for line in text.splitlines():
        stripped = line.strip()
        if not line.startswith((" ", "\t")) and stripped.rstrip(":") == "layers":
            in_layers = True
            continue
        if in_layers:
            if line and not line[0].isspace():
                return None
            body = stripped.lstrip("#").strip()
            if body == "- " + layer:
                return not stripped.startswith("#")
    return None


def _set_critic_listed(text, critic, on):
    """把 critic_manager 的 critics: 列表里的 `- <critic>` 注释掉 / 放开。

    和 layer 同理：`enabled: false` 只是块里的参数，列表里还在就会被实例化。
    实测 point_cloud_layer 就是这么"改了 enabled 但还在跑"的，所以这里直接摘列表。
    """
    lines = text.splitlines(True)
    out, in_list = [], False
    hit = False
    for line in lines:
        stripped = line.strip()
        indent = len(line) - len(line.lstrip()) if line.strip() else 0
        if stripped.rstrip(":") == "critics" and line.startswith("    "):
            in_list = True
            list_indent = indent
            out.append(line)
            continue
        if in_list:
            if line.strip() and indent <= list_indent:
                in_list = False
                out.append(line)
                continue
            body = stripped.lstrip("#").strip()
            if body == "- " + critic:
                lead = line[: len(line) - len(line.lstrip())]
                if on:
                    out.append("%s- %s\n" % (lead, critic))
                else:
                    out.append("%s# - %s\n" % (lead, critic))
                hit = True
                continue
        out.append(line)
    return "".join(out) if hit else text


def _set_critic_weight(text, critic, value):
    """改 4 空格缩进的 critic 块里的 cost_weight（MPPI 的 critics 就这一层缩进）。"""
    lines = text.splitlines(True)
    out, inside = [], False
    for line in lines:
        stripped = line.strip()
        if line.startswith("    ") and not line.startswith("     ") and stripped.rstrip(":") == critic:
            inside = True
            out.append(line)
            continue
        if inside:
            if line.strip() and not line.startswith("     "):
                inside = False
            elif stripped.startswith("cost_weight:"):
                indent = line[: len(line) - len(line.lstrip())]
                out.append("%scost_weight: %s\n" % (indent, value))
                continue
        out.append(line)
    return "".join(out)


def _set_critic_param(text, critic, key, value):
    """改某个 critic 块里的任意参数（如 threshold_to_consider）。"""
    out, inside = [], False
    for line in text.splitlines(True):
        stripped = line.strip()
        if line.startswith("    ") and not line.startswith("     ") and stripped.rstrip(":") == critic:
            inside = True
            out.append(line)
            continue
        if inside:
            if line.strip() and not line.startswith("     "):
                inside = False
            elif stripped.startswith(key + ":"):
                indent = line[: len(line) - len(line.lstrip())]
                out.append("%s%s: %s\n" % (indent, key, value))
                continue
        out.append(line)
    return "".join(out)


def _set_critic_debug(text, critic, on):
    """在 critic 块的第一个子项位置插入/去掉 `log_level: debug`。

    厂家的 `path collide in {} at index {}` 就是 debug 级，`{}` 里是 costmap 名字，
    这是唯一能让厂家进程自己说清"是哪层挡的"的办法。
    """
    key = "log_level:"
    out, inside = [], False
    for line in text.splitlines(True):
        stripped = line.strip()
        if line.startswith("    ") and not line.startswith("     ") and stripped.rstrip(":") == critic:
            inside = True
            out.append(line)
            if on:
                out.append("      log_level: debug\n")
            continue
        if inside:
            if line.strip() and not line.startswith("     "):
                inside = False
            elif stripped.startswith(key):
                # 已经有 log_level 时按需要改写；关掉就整行删掉
                if not on:
                    continue
                out.append("      log_level: debug\n")
                continue
        out.append(line)
    return "".join(out)


def _critic_weight(text, critic):
    lines = text.splitlines()
    inside = False
    for line in lines:
        stripped = line.strip()
        if line.startswith("    ") and not line.startswith("     ") and stripped.rstrip(":") == critic:
            inside = True
            continue
        if inside:
            if line.strip() and not line.startswith("     "):
                return None
            if stripped.startswith("cost_weight:"):
                return float(stripped.split(":", 1)[1].strip())
    return None


def _restart_pnc():
    """杀掉导航进程，交给 launcher 自动拉起（实测 2s 内）。

    pnc 是 root 起的，我们在 agi 下要 sudo；密码统一走 config.SUDO_PASS
    （环境变量或 .sudo_pass 文件，仓库里不存）。
    """
    pids = _pnc_pids()
    if not pids:
        return {"ok": False, "error": "没找到导航进程"}
    # 建图会话就活在 pnc 进程里：这里一杀，正在建的整张图直接报废（现场 11-27
    # 调一次速度就把 13:17 开始的建图打死，最后只存下 0 个点的半张图）。
    if getattr(state, "_mapping_active", False):
        return {"ok": False, "error": "正在建图：重启导航会中断建图并丢掉本次数据，"
                                      "先保存地图或停掉建图，再调一次参数"}
    password = config.SUDO_PASS
    if not password:
        # 没密码时 sudo 只会回 "Sorry, try again"，看不出真实原因。
        # 直接说清楚：文件改了，但进程没重启，所以不生效。
        return {"ok": False, "error": "没配 sudo 密码，导航没重启（改动不生效）："
                                      "在 nav_hmi 目录放 .sudo_pass 文件，或设 NAVHMI_SUDO_PASS"}
    _stage("正在停厂家导航进程 %s…" % ",".join(str(p) for p in pids))
    try:
        proc = subprocess.run(
            ["sudo", "-S", "-k", "kill"] + [str(pid) for pid in pids],
            input=password + "\n", capture_output=True, text=True, timeout=15,
        )
    except (OSError, subprocess.SubprocessError) as exc:
        return {"ok": False, "error": "kill 失败: %s" % exc}
    if proc.returncode != 0:
        return {"ok": False, "error": "kill 返回 %s: %s" % (proc.returncode, proc.stderr.strip()[:120])}
    _stage("等 launcher 把导航拉起来（一般 3~5s）…")
    deadline = time.time() + 15.0
    while time.time() < deadline:
        time.sleep(0.3)
        new = _pnc_pids()
        if new and not set(new) & set(pids):
            # 导航换了新进程，旧 GDK 句柄大概率失效。重建 + 主动探测：
            # 探通了就省一次自重启（14s→4s），探不通就立刻排重启，不用干等 10s。
            _stage("新进程已起来（%s），探测控制句柄…" % ",".join(str(n) for n in new))
            from .chassis import _rebuild_pnc, probe_after_nav_restart
            _rebuild_pnc("nav restarted %s -> %s" % (pids, new))
            alive = probe_after_nav_restart("avoid restart %s -> %s" % (pids, new))
            _trace("avoid restart pnc %s -> %s handle=%s"
                   % (pids, new, "ok" if alive else "dead, 排自重启"))
            return {"ok": True, "old": pids, "new": new,
                    "handle": "ok" if alive else "restarting",
                    "took": round(15.0 - (deadline - time.time()), 1)}
    return {"ok": False, "error": "导航进程没被重新拉起，需要手动重启 genie_app.service"}


def avoid_apply(mode, radius=None):
    """mode: on（还原厂家原值）/ soft（只改膨胀）/ off（关实时障碍层+动态障碍惩罚）。"""
    mode = str(mode or "").lower()
    if mode not in MODES:
        raise ValueError("未知模式: %s" % mode)
    radius = float(radius or MODE_RADIUS[mode])
    radius = max(0.20, min(0.85, radius))
    changed = []

    if mode == "on":
        for name in COSTMAPS + MPPIS:
            if _restore(name):
                changed.append(name)
    else:
        for name in COSTMAPS:
            text = _read(name)
            if text is None:
                continue
            _backup(name)
            # 所有模式都只该动该动的东西：soft 只改膨胀半径，别的全留原厂，
            # 这样出问题时能一口咬定是膨胀造成的（实测 21:14 那次就是：
            # 目标离墙 0.65m，原厂 0.85 的膨胀把整条路径尾巴都盖住了）。
            new = _set_inflation(text, radius)
            if mode == "off":
                # off 才关实时激光层；soft 保持原厂开启。
                new = _set_layer(new, "point_cloud_layer", False)
                # 光改块里的 enabled 不可靠，必须从 layers 列表里摘掉，
                # LayeredCostmap 是按列表实例化的，列表里还在就继续吃激光点。
                new = _set_layer_listed(new, "point_cloud_layer", False)
            if new != text:
                _write(name, new)
                changed.append(name)
        # 动态障碍惩罚同理：off 关、soft/on 开。真正生效的是 *_omni*。
        for name in MPPIS:
            if mode != "off":
                # soft 只该改膨胀：别的 mppi 文件一律按原件还原，
                # 免得顺手把没被加载的变体也改出差异，排查时干扰判断。
                if _restore(name):
                    changed.append(name)
                continue
            text = _read(name)
            if text is None:
                continue
            _backup(name)
            new = _set_critic_enabled(text, "mppi_dynamic_obstacles_critic", False)
            # 注意：不能把这个 critic 从 critics 列表里摘掉——实测摘掉后
            # quark_navigation 启动就 SIGABRT（exit 134）死循环，控制器里应该是
            # 按名字直接取这个 critic 的。所以只改块里的 enabled。
            # 100 的权重下倒车几乎被判死，off 顺手压下来。
            new = _set_critic_weight(new, "mppi_prefer_forward_critic",
                                     PREFER_FORWARD_WEIGHT[mode])
            if new != text:
                _write(name, new)
                changed.append(name)
        # 感知的动态障碍层：它挂在 filtered_costmap 的 layers 列表里，一直生效，
        # 规划器 map_type:1 读的就是这层。只关 point_cloud_layer 是关不干净的。
        if mode == "off":
            text = _read(DYNAMIC_LAYER_FILE)
            if text is not None:
                _backup(DYNAMIC_LAYER_FILE)
                new = _set_layer(text, "dynamic_obstacles_layer", False)
                new = _set_layer_listed(new, "dynamic_obstacles_layer", False)
                if new != text:
                    _write(DYNAMIC_LAYER_FILE, new)
                    changed.append(DYNAMIC_LAYER_FILE)

    _cache.update(at=0.0, value=None)
    _trace("avoid apply mode=%s radius=%.2f changed=%s" % (mode, radius, changed))
    # 后台重启：接口立刻返回，前端按 avoid.restart 里的阶段显示进度。
    restart = schedule_restart() if changed else {"ok": True, "skipped": True}
    _cache.update(at=0.0, value=None)
    out = avoid_status()
    out.update(changed=changed, restart=restart, mode=mode)
    if changed and not restart.get("ok"):
        out["warning"] = "配置已改，但导航没重启成功，新参数还没生效"
    return out


# 到点最后 1m 为什么会"蹭"：官方 mppi_controller_omni.yaml 里，所有指向目标的
# critic 都带 `threshold_to_consider: 1.0`，语义是"车离目标小于 1m 就整段跳过"。
# 于是最后 1m 内既没有指向目标的引力（goal_critic / path_follow_critic），
# 也没有"别倒车"的约束（prefer_forward_critic），代价面几乎是平的；
# MPPI 只受噪声和 use_last_cmd_vel 摆布，就慢慢晃。实测 22:19 那次：
# 先走到 0.204m，然后以 ~4.5cm/s 倒回 0.336m 停住，SimpleGoalChecker 的
# 5cm 容差永远进不去。把阈值收到 0.05 就能让引力一直撑到最后 5cm。
GOAL_PULL_CRITICS = ("mppi_goal_critic", "mppi_path_follow_critic")

# 打开 debug 后厂家会打印"这个 index 是在哪个 costmap 里撞的"。
DEBUG_CRITICS = ("mppi_path_follow_critic", "mppi_cost_critic")


def _restore_3d_values(text, bak_text):
    """按原件顺序把每个 enable_3d 的值写回去。

    不能简单地"全写成 true"：厂家给的是**混合**状态
    （mppi_path_follow_critic 出厂就是 false）。全改 true 等于凭空打开
    一处厂家本来就关着的 3D 检查，行为就不对了。
    """
    values = [match.group(2) for match in _3D_RE.finditer(bak_text)]
    if not values:
        return text
    pool = iter(values)

    def take(match):
        try:
            value = next(pool)
        except StopIteration:
            return match.group(0)
        return match.group(1) + value

    return _3D_RE.sub(take, text)


def set_3d(on, restart=True):
    """末端对齐的 3D 避障开关。

    on=False 只关 3D，`enable_collision_check` 保持 true（2D 碰撞还在兜底），
    所以不是"把避障关了"，是"不再用 3D 点云判碰撞"。

    改哪几个：stabilization_controller{,_odom,_target}.yaml（顶层键）
    + mppi_controller_omni.yaml（critic 里的缩进键，普通模式主力）。
    改完要重启导航进程才生效（controller_server 只在启动时读 yaml）。
    """
    on = bool(on)
    changed = []
    for name in STABILIZATIONS + MPPI_3D:
        text = _read(name)
        if text is None:
            continue
        if _3D_RE.search(text) is None:
            continue                      # 这个变体没有这个键就别乱加
        bak = _path(name) + BACKUP_3D
        bak_text = None
        if os.path.exists(bak):
            try:
                with open(bak) as handle:
                    bak_text = handle.read()
            except OSError:
                bak_text = None
        if on and bak_text is None:
            # 没动过这个文件，那就是原厂状态，开回来不该改它
            continue
        if not on and bak_text is None:
            bak_text = text
            try:
                with open(bak, "w") as handle:
                    handle.write(text)
            except OSError as exc:
                _trace("3d backup fail %s: %s" % (name, exc))
                continue
        new = _restore_3d_values(text, bak_text) if on else _3D_RE.sub(
            lambda m: m.group(1) + "false", text)
        if new != text:
            _write(name, new)
            changed.append(name)
    _cache.update(at=0.0, value=None)
    _trace("3d %s changed=%s" % ("on" if on else "off", changed))
    out = {"ok": True, "enable_3d": on, "changed": changed}
    if changed and restart:
        out["restart"] = schedule_restart("avoid_3d %s" % ("on" if on else "off"))
    elif changed:
        out["restart"] = {"ok": True, "skipped": True}
    else:
        out["note"] = "已经是这个状态，没改文件"
    return out


def status_3d():
    """当前 3D 状态：任一文件还有 true 就算开着。"""
    files, on = [], False
    for name in STABILIZATIONS + MPPI_3D:
        text = _read(name)
        if text is None:
            continue
        matches = _3D_RE.findall(text)
        if not matches:
            continue
        values = [value == "true" for _prefix, value in matches]
        files.append({"file": name, "enable_3d": any(values),
                      "true_count": sum(values), "total": len(values),
                      "backup": os.path.exists(_path(name) + BACKUP_3D)})
        on = on or any(values)
    return {"enable_3d": on, "files": files}


def set_path_occupancy(ratio=1.0):
    """放开 path_follow_critic 的 max_path_occupancy_ratio（默认 0.05）。

    官方注释 `only align with free path`：路径上被判占用的比例超过这个值，
    整个"沿路径对齐"代价项就被关掉——机器人立刻失去沿路径前进的主要拉力，
    只剩噪声和 use_last_cmd_vel，表现就是原地蹭。
    所以这个值本身就是"前方有东西就蹭"的放大器。
    """
    value = round(max(0.0, min(1.0, float(ratio))), 3)
    changed = []
    for name in MPPIS:
        text = _read(name)
        if text is None:
            continue
        new = _set_critic_param(text, "mppi_path_follow_critic",
                                "max_path_occupancy_ratio", value)
        if new != text:
            _backup(name)
            _write(name, new)
            changed.append(name)

    _cache.update(at=0.0, value=None)
    _trace("path occupancy ratio=%.3f changed=%s" % (value, changed))
    # 后台重启：接口立刻返回，前端按 avoid.restart 里的阶段显示进度。
    restart = schedule_restart() if changed else {"ok": True, "skipped": True}
    _cache.update(at=0.0, value=None)
    out = avoid_status()
    out.update(changed=changed, restart=restart, mode="occupancy %.3f" % value)
    if changed and not restart.get("ok"):
        out["warning"] = "配置已改，但导航没重启成功，新参数还没生效"
    return out


def _set_arm_factors(text, factor):
    """把 link_to_inflation_factor 里机械臂的球也一起改。

    实测（2026-10-30）碰撞球一共 20 个，其中 6 个是机械臂：
        x=0.640 y=±0.25 z=0.82 半径 0.160 离基座 0.70m  → 外沿 0.86m
        z 最高 1.411m（双臂抬起的姿态）
    而厂家把 `arm_l_link5/7`、`arm_r_link5/7` 显式写成 1.5，**不受全局默认值影响**。
    以前只改 base_link，躯干球从 0.362 缩到再小也没用，避障范围由机械臂的 0.86m
    决定，所以网页怎么调都"变化不大"。
    """
    out, in_sec, sec_indent = [], False, -1
    for line in text.splitlines(True):
        stripped = line.strip()
        indent = len(line) - len(line.lstrip())
        if not in_sec:
            if stripped.rstrip(":") == "link_to_inflation_factor":
                in_sec, sec_indent = True, indent
            out.append(line)
            continue
        if stripped and indent <= sec_indent:
            in_sec = False
            out.append(line)
            continue
        if stripped.startswith("arm_") and ":" in stripped:
            key = stripped.split(":", 1)[0]
            comment = ""
            if "#" in stripped:
                comment = " " + stripped[stripped.index("#"):].rstrip("\n")
            out.append(" " * indent + "%s: %s%s\n" % (key, factor, comment))
            continue
        out.append(line)
    return "".join(out)


def _write_body_factor(factor):
    """只写 robot_node.yaml，不重启。返回改动的文件列表。"""
    changed = []
    for name in BODY_FILES:
        text = _read(name)
        if text is None:
            continue
        new = _set_nested(text, "link_to_inflation_factor", "base_link", factor)
        # 没写进 link_to_* 的 link 用这个全局默认值，不一起改就是"改了没效果"。
        new = _set_nested(new, "sphere_decomposition", "inflation_factor", factor)
        # 机械臂是显式 1.5，全局默认值管不到，必须单独改（见 _set_arm_factors）。
        new = _set_arm_factors(new, factor)
        if new != text:
            _backup(name)
            _write(name, new)
            changed.append(name)
    return changed


def _write_costmap_radius(value):
    """只写 5 个 costmap 的 inflation_radius，不重启。"""
    changed = []
    for name in COSTMAPS:
        text = _read(name)
        if text is None:
            continue
        new = _set_inflation(text, value)
        if new != text:
            _backup(name)
            _write(name, new)
            changed.append(name)
    return changed


def set_body_radius(radius=None, factor=None):
    """调厂家的车体碰撞球上限 / 膨胀系数。

    g02/robot_node.yaml:
      link_to_max_radius:      base_link: 0.4   ← 碰撞球半径**上限**
      link_to_inflation_factor: base_link: 1.4  ← 厂家注释 "for about 16cm inflation"

    实测（2026-10-30，量 /pnc/robot_sphere_set）：
      factor 1.0 → 最大球半径 0.3618m
      factor 1.4 → 最大球半径 0.5065m（比值正好 1.400）
    所以 factor 是直接缩放碰撞球的有效旋钮。但注意它只在**小于 inflation_radius**
    时才看得出来：radius 还是 0.85 时两种球都远小于它，改了没感觉。

    factor 下限 1.0：小于 1 等于让球比 URDF 实际几何还小，那不是"少膨胀"，
    是骗系统说车比实际窄，会真撞。要再小只能动 max_radius（上限）。
    """
    if factor is not None:
        factor = max(FACTOR_MIN, min(FACTOR_MAX, float(factor)))
    if radius is not None:
        radius = max(0.20, min(0.85, float(radius)))
    changed = []
    if factor is not None:
        changed += _write_body_factor(factor)
    if radius is not None:
        for name in BODY_FILES:
            text = _read(name)
            if text is None:
                continue
            new = _set_nested(text, "link_to_max_radius", "base_link", radius)
            if new != text:
                _backup(name)
                _write(name, new)
                if name not in changed:
                    changed.append(name)

    _cache.update(at=0.0, value=None)
    _trace("body radius=%s factor=%s changed=%s" % (radius, factor, changed))
    # 后台重启：接口立刻返回，前端按 avoid.restart 里的阶段显示进度。
    restart = schedule_restart() if changed else {"ok": True, "skipped": True}
    _cache.update(at=0.0, value=None)
    out = avoid_status()
    out.update(changed=changed, restart=restart,
               mode="body radius=%s factor=%s" % (radius, factor))
    if changed and not restart.get("ok"):
        out["warning"] = "配置已改，但导航没重启成功，新参数还没生效"
    return out


def tune_inflation(factor=None, radius=None):
    """一次改两处膨胀，只重启一次导航。

    factor: robot_node.yaml 的 inflation_factor（车体碰撞球余量）
    radius: costmap 的 inflation_radius（离墙多远开始躲）

    这两个是不同层的东西，最终"车离墙多近"取两者里**更大**的那个：
      factor=1.0 → 球 0.362m；radius=0.45 → 障碍 0.45m
      ⇒ 现在实际是 0.45m 在约束（0.45 > 0.362）
    所以 radius 降到 0.36 以下就没收益了，球会接管成新地板。
    """
    changed = []
    if factor is not None:
        factor = round(max(FACTOR_MIN, min(FACTOR_MAX, float(factor))), 2)
        changed += _write_body_factor(factor)
    if radius is not None:
        radius = round(max(RADIUS_MIN, min(RADIUS_MAX, float(radius))), 2)
        changed += _write_costmap_radius(radius)

    _cache.update(at=0.0, value=None)
    _trace("tune factor=%s radius=%s changed=%s" % (factor, radius, changed))
    # 后台重启：接口立刻返回，前端按 avoid.restart 里的阶段显示进度。
    restart = schedule_restart() if changed else {"ok": True, "skipped": True}
    _cache.update(at=0.0, value=None)
    out = avoid_status()
    out.update(changed=changed, restart=restart,
               mode="tune factor=%s radius=%s" % (factor, radius))
    if changed and not restart.get("ok"):
        out["warning"] = "配置已改，但导航没重启成功，新参数还没生效"
    return out


def set_layer(name, on):
    """把某一层从所有 costmap 的 layers 列表里摘掉/放回（逐层排除用）。

    静态地图已经证明是空的、碰撞点也在膨胀区外，剩下的唯一可能就是在
    costmap 里但不在静态地图里的层（virtual_wall_layer 最典型）。
    光改块里的 enabled 不生效，必须动 layers 列表，LayeredCostmap 是按列表实例化的。
    """
    changed = []
    for fname in COSTMAPS + [DYNAMIC_LAYER_FILE]:
        text = _read(fname)
        if text is None:
            continue
        new = _set_layer_listed(text, name, bool(on))
        new = _set_layer(new, name, bool(on))
        if new != text:
            _backup(fname)
            _write(fname, new)
            changed.append(fname)

    _cache.update(at=0.0, value=None)
    _trace("layer %s=%s changed=%s" % (name, bool(on), changed))
    # 后台重启：接口立刻返回，前端按 avoid.restart 里的阶段显示进度。
    restart = schedule_restart() if changed else {"ok": True, "skipped": True}
    _cache.update(at=0.0, value=None)
    out = avoid_status()
    out.update(changed=changed, restart=restart,
               mode="layer %s=%s" % (name, "on" if on else "off"))
    if changed and not restart.get("ok"):
        out["warning"] = "配置已改，但导航没重启成功，新参数还没生效"
    return out


def set_critic_debug(on=True):
    """给控制器的碰撞判定 critic 打开/关闭 debug 日志（让厂家自己说撞在哪层）。"""
    changed = []
    for name in MPPIS:
        text = _read(name)
        if text is None:
            continue
        new = text
        for critic in DEBUG_CRITICS:
            new = _set_critic_debug(new, critic, bool(on))
        if new != text:
            _backup(name)
            _write(name, new)
            changed.append(name)

    _cache.update(at=0.0, value=None)
    _trace("critic debug=%s changed=%s" % (bool(on), changed))
    # 后台重启：接口立刻返回，前端按 avoid.restart 里的阶段显示进度。
    restart = schedule_restart() if changed else {"ok": True, "skipped": True}
    _cache.update(at=0.0, value=None)
    out = avoid_status()
    out.update(changed=changed, restart=restart,
               mode="critic-debug %s" % ("on" if on else "off"))
    if changed and not restart.get("ok"):
        out["warning"] = "配置已改，但导航没重启成功，新参数还没生效"
    return out


def apply_goal_pull(threshold=0.05):
    """把"离目标多近就不再管"从 1.0m 收到 threshold（默认 5cm）。"""
    value = round(max(0.02, min(0.95, float(threshold))), 3)
    changed = []
    for name in MPPIS:
        text = _read(name)
        if text is None:
            continue
        new = text
        for critic in GOAL_PULL_CRITICS:
            new = _set_critic_param(new, critic, "threshold_to_consider", value)
        if new != text:
            _backup(name)
            _write(name, new)
            changed.append(name)

    _cache.update(at=0.0, value=None)
    _trace("goal pull threshold=%.3f changed=%s" % (value, changed))
    # 后台重启：接口立刻返回，前端按 avoid.restart 里的阶段显示进度。
    restart = schedule_restart() if changed else {"ok": True, "skipped": True}
    _cache.update(at=0.0, value=None)
    out = avoid_status()
    out.update(changed=changed, restart=restart, mode="goal-pull %.3f" % value)
    if changed and not restart.get("ok"):
        out["warning"] = "配置已改，但导航没重启成功，新参数还没生效"
    return out
