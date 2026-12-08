"""导航参数落盘：网页限速 → mppi / servo 配置；到点容差 → 恢复官方默认。

只做文件读写和正则替换，不碰 GDK。改完要重启导航进程才完全生效，
所以函数返回"实际改到哪几个文件"，由前端提示。
"""
import json
import os
import re

from .. import config

from ..base import state
from ..base.trace import _trace


def _load_nav_speed():
    try:
        data = json.load(open(config.NAV_SPEED_FILE))
        state._nav_speed["vx"] = max(
            config.NAV_SPEED_MIN, min(config.LIN_MAX, float(data.get("vx", config.NAV_SPEED_DEFAULT)))
        )
    except (OSError, ValueError, TypeError):
        pass


def _save_nav_speed():
    try:
        with open(config.NAV_SPEED_FILE, "w") as handle:
            json.dump({"vx": float(state._nav_speed["vx"])}, handle)
    except OSError:
        pass


def nav_speed():
    return {"ok": True, "vx": float(state._nav_speed["vx"]), "max": config.LIN_MAX}


# ---------------------------------------------------------------- 二次微调开关
def _load_micro():
    """开机恢复上次的开关状态；文件不存在就用 config 里的默认值。"""
    state._micro["on"] = bool(config.MICRO_ENABLED)
    try:
        data = json.load(open(config.MICRO_FILE))
        state._micro["on"] = bool(data.get("on", config.MICRO_ENABLED))
    except (OSError, ValueError, TypeError):
        pass


def _save_micro():
    try:
        with open(config.MICRO_FILE, "w") as handle:
            json.dump({"on": bool(state._micro["on"])}, handle)
    except OSError:
        pass


def micro_status():
    return {"ok": True, "on": bool(state._micro["on"]),
            "note": "" if state._micro["on"] else "已关闭：到点差几厘米也不补，只看官方规划器走到哪"}


def set_micro(on):
    """二次微调总开关。**不需要重启任何进程**——它是我们自己代码里的分支。

    和 3D 开关不一样：3D 改的是厂家 yaml，controller_server 只在启动时读，
    所以必须重启导航（还会顺带把 GDK 句柄搞坏）。这个开关纯粹是我们这边
    要不要抢底盘，拨完下一拍就生效。
    """
    state._micro["on"] = bool(on)
    _save_micro()
    _trace("micro set on=%s" % state._micro["on"])
    return micro_status()


def nav_speed_status():
    """限速诊断：每个 mppi 文件里到底有哪些速度键、当前是多少。

    给 ./avoid.sh speed 用。"调了没反应"要么改到了没人加载的文件，
    要么压了 MPPI 不读的键，这个输出能直接看出来是哪一种。
    """
    files = _nav_speed_scan()
    keys = sorted({key for item in files for key in item["values"]})
    # caps：各类速度的**实际生效值**（取所有文件里最宽松的那个，因为最松的说了算）。
    # 全向底盘只看 vx 会误判：vx=0.1 但 vy=0.5 时，车照样横向嗖地过去。
    caps = {}
    for key in ("vx_max", "vy_max", "vx_min", "wz_max", "max_vel"):
        vals = [item["values"][key] for item in files if key in item["values"]]
        if vals:
            caps[key] = round(max(vals) if key != "vx_min" else min(vals), 3)
    return {
        "ok": True,
        "vx": float(state._nav_speed["vx"]),
        "files": files,
        "keys_seen": keys,
        "caps": caps,
        "limits_vy": "vy_max" in keys,   # 横移有没有被一起限（全向底盘必须为 True）
        "limits_reverse": "vx_min" in keys,
        "likely_ignored": not any(key in keys for key in ("vx_max", "max_vel",
                                                          "desired_linear_vel")),
    }


def _nav_idle():
    """导航是否空闲。跑着任务时不能杀进程，否则直接把导航打断。

    state 0=空闲、7/8/9=结束态。type=3 的遥控残留任务（state=7）也算空闲，
    以前只看 type==0，遥控一退出就永远判成"忙"，改速度永远不生效。
    """
    try:
        task = state._pnc.get_task_state()
    except Exception:
        return False
    return int(getattr(task, "state", 0) or 0) in (0, 7, 8, 9)


def set_nav_speed(vx):
    """导航最高线速度。GDK NaviReq 不带速度，改规划器配置里的限速键。

    controller_server 只在启动时读 yaml，所以写完必须重启导航才生效——
    以前只写文件不重启，是"调了没反应"的第二个原因。

    返回值里的 `matched` 是**真正被改到的键**。以前只报改了哪几个文件，
    看不出改的是不是 MPPI 真正读的那个键（比如压了 max_vel 但 MPPI 用的是
    vx_max），于是一路显示"已生效"而车照样快。
    """
    state._nav_speed["vx"] = max(config.NAV_SPEED_MIN, min(config.LIN_MAX, float(vx)))
    _save_nav_speed()
    applied, matched = _apply_nav_speed_files(state._nav_speed["vx"])
    _trace("nav_speed set vx=%.2f applied=%s matched=%s" % (state._nav_speed["vx"], applied, matched))
    out = {"ok": True, "vx": float(state._nav_speed["vx"]),
           "applied": applied, "matched": matched, "restarted": False}
    if not matched:
        # 一个限速键都没认出来：说明这些 mppi 文件里根本没有我们认识的键。
        # 必须说清楚，否则"已记下"听起来像成功了。
        out["warn"] = "没有找到可改的限速参数，速度不会变（见 ./avoid.sh speed）"
        return out
    # 返回生效值，前端能直接显示"前进/横移/倒车都限到多少"——
    # 只报 vx 会让人以为限住了，实际横移还在飞奔（全向底盘的坑）。
    out["caps"] = nav_speed_status().get("caps") or {}
    # applied 为空只说明"值已经就是这个数"，键是认得的，照样要重启才生效。
    if not applied:
        out["note"] = "参数已是这个值，无需改写"
    # 建图中重启会中断建图，先拦住并说清楚；空闲才自动重启。
    if getattr(state, "_mapping_active", False):
        out["warn"] = "限速已写入，但正在建图；停掉建图后再调一次才生效（重启会打断建图）"
        return out
    # 导航/遥控进行中杀进程会中断任务，留给用户停稳后再调。
    if not _nav_idle():
        out["warn"] = "限速已写入，但导航正在运行，停稳后再调一次才生效"
        return out
    from . import avoid
    try:
        # 后台重启：这个接口以前要等满 kill+拉起+探句柄（最长 25s），
        # 期间网页所有请求都排队，看起来就是"改个速度卡死半天"。
        res = avoid.schedule_restart("nav_speed")
        out["restarted"] = bool(res.get("ok"))
        out["restart"] = res
        if not res.get("ok"):
            out["warn"] = "限速已写入，导航重启没排上：%s" % res.get("error")
    except Exception as exc:
        out["warn"] = "限速已写入，导航重启出错：%s" % exc
        _trace("nav_speed restart fail err=%s" % exc)
    return out


def nav_param_files():
    """真正被 controller_server 加载的 mppi 参数文件。

    厂家在主配置里用 `${yaml:../common/xxx.yaml}` 引用具体文件。MPPIControllerOmni
    实际读的是 mppi_controller_omni_box.yaml，写死清单里有 omni.yaml 没有 omni_box，
    于是限速全改到没人加载的文件上——这就是"调了没反应"的根因。这里按引用解析，
    厂家以后换文件也能跟上；解析不到才退回 config.NAV_PARAM_FILES。
    """
    base = os.path.dirname(config.CONTROLLER_SERVER_YAML)
    try:
        text = open(config.CONTROLLER_SERVER_YAML).read()
    except OSError:
        return list(config.NAV_PARAM_FILES)
    found = []
    for match in re.finditer(r"\$\{yaml:([^}]+)\}", text):
        rel = match.group(1).strip()
        if "mppi" not in os.path.basename(rel):
            continue
        path = os.path.normpath(os.path.join(base, rel))
        if os.path.exists(path) and path not in found:
            found.append(path)
    return found or list(config.NAV_PARAM_FILES)


def _nav_speed_baseline(path):
    """限速的基准文本：厂家原版 .orig 优先，其次本工具第一次改前的备份。

    必须用基准算"原值"，但**不能整文件拿它覆盖回去**：基准是第一次改限速之前的样子，
    那时还没关 3D 避障。整文件写回去会把后来改的 enable_3d 悄悄还成 true ——
    和之前"容差还原冲掉 enable_3d"是同一类毛病，改了没效果还不报错。
    所以现在只用基准**取原值**，写入发生在当前文件上（见 _apply_nav_speed_files）。
    """
    for cand in (path + ".orig", path + ".nav_hmi.bak"):
        try:
            return open(cand).read()
        except OSError:
            continue
    try:
        return open(path).read()
    except OSError:
        return None


# 限速要压的键。
#   vx_max / desired_linear_vel / speed_limit  nav2 系 MPPI 的常见写法
#   max_vel / max_reverse_vel / cmd_vx_max     厂家 fork / servo 层的写法
#   vy_max                                     全向底盘的横移线速度
#
# 横移和前进用同一个滑杆。上限都是滑杆值，并且不会超过厂家原值。
# 2026-11-03 曾把横移保底在 0.5：一起压到 0.2 时绕障会左右晃、过不去。
# 现场要求前后左右一起调，保底去掉。倒车本来就跟滑杆走。
# 末端对齐文件（stabilization_controller*.yaml）不走这个保底，跟 GOAL_ALIGN_VX。
SPEED_KEYS = ("vx_max", "vy_max", "max_vel", "max_reverse_vel", "cmd_vx_max",
              "desired_linear_vel", "speed_limit")
LATERAL_MIN = 0.0    # 横移不保底，跟滑杆一起降
# 倒车不设保底：保底给 0.5 时，导航限速调到 0.15 反而倒车 0.5，比前进快 3 倍，
# 现场就是"后退突然窜一下"。倒车跟导航限速一致，谁也不会比滑杆快。
REVERSE_MIN = 0.0
# 负值键（倒车）：vx_min: -0.5 表示可以倒着跑 0.5m/s，同样是"感觉很快"的来源。
# 不能套用 min()——min(-0.5, 0.1) = -0.5，等于没限。往 0 靠才对：max(-0.5, -0.1) = -0.1。
NEG_SPEED_KEYS = ("vx_min", "vy_min")
# 诊断时额外看一眼这些（**不参与限速**，只是让人看到全貌）：
# 调速时看到 wz_max 还是 1.2，就能判断"慢不下来"是不是转向在拖（角速度语义不同，不一起压）。
SCAN_KEYS = SPEED_KEYS + NEG_SPEED_KEYS + ("wz_max",)


def _speed_re(key):
    # 用 [ \t]* 而不是 \s*：\s 会跨行，匹配点可能跑到上一行去，替换范围就不对了。
    # 负号必须一起匹配：vx_min: -0.5 这种倒车上限，漏了负号就整条匹配不上。
    return re.compile(r"(?m)^([ \t]*%s:[ \t]*)(-?[0-9.]+)" % re.escape(key))


def _first_speed(text, key):
    """文件里第一个该键的数值；没有就 None。"""
    match = _speed_re(key).search(text or "")
    if not match:
        return None
    try:
        return float(match.group(2))
    except ValueError:
        return None


def _set_speed(text, key, value):
    """把第一个该键的数值改成 value（其余原样）。"""
    return _speed_re(key).sub(
        lambda m: "%s%.3f" % (m.group(1), float(value)), text, count=1)


def stab_param_files():
    """末端对齐控制器（StabilizationController）的参数文件。

    和 mppi 分开列：这些文件里的 vx_max/vy_max 是**末端对齐**用的，
    出厂 1.0~1.5 m/s，比导航限速大一个数量级。不一起压，"末尾冲位"永远在。
    """
    return [path for path in getattr(config, "STAB_PARAM_FILES", [])
            if os.path.exists(path)]


def _aligned_vx(vx):
    """末端对齐的速度上限：导航限速和 GOAL_ALIGN_VX 取小的。

    这样用户把导航速度调高时，最后几厘米还是温柔的（用户要的是"别冲位"，
    不是"全程慢"）。
    """
    try:
        ceiling = float(getattr(config, "GOAL_ALIGN_VX", 0.15))
    except (TypeError, ValueError):
        ceiling = 0.15
    return min(float(vx), max(0.05, ceiling))


def _nav_speed_scan(paths=None):
    """把每个 mppi / 末端对齐文件里所有速度键的当前值列出来。

    "调了没反应"多半是改了没被加载的键或文件，光看返回值看不出来。
    这里直接报真值，一眼就知道 MPPI 到底读的是哪个键。
    """
    out = []
    for path in (paths or (nav_param_files() + stab_param_files())):
        try:
            text = open(path).read()
        except OSError:
            continue
        found = {key: _first_speed(text, key) for key in SCAN_KEYS}
        found = {key: val for key, val in found.items() if val is not None}
        array = re.search(r"(?m)^[ \t]*max_velocities:[ \t]*\[([^\]]+)\]", text)
        if array:
            found["max_velocities"] = array.group(1).strip()
        out.append({"file": os.path.basename(path), "values": found})
    return out


def _apply_nav_speed_files(vx):
    """改 mppi 的限速，改完由调用方重启导航，否则进程还跑着旧参数。

    两条规矩：
      1. **只许往下限，不许往上抬**：`max_reverse_vel` 官方是 0.0（不许倒车），
         一律写成本值等于把倒车打开了，属于改语义而不是限速。
      2. **在"当前文件"上改，只拿基准算原值**：这样既不会越调越慢
         （原值取自基准，不是上次改的结果），也不会把别处改过的项冲掉。

    末端对齐文件（stabilization_controller*.yaml）用更严的上限（GOAL_ALIGN_VX）：
    出厂 vx_max 1.0~1.5，只压到导航速度的话，滑杆调高时末尾还是会冲。
    """
    vx = float(vx)
    touched, detail = [], {}
    # (文件, 该文件的速度上限, 是否允许横移/倒车保底)
    targets = [(path, vx, True) for path in nav_param_files()]
    targets += [(path, _aligned_vx(vx), False) for path in stab_param_files()]

    for path, cap, lateral_ok in targets:
        try:
            cur = open(path).read()
        except OSError:
            continue
        base = _nav_speed_baseline(path)
        if base is None:
            continue
        lateral_cap = max(cap, LATERAL_MIN) if lateral_ok else cap
        reverse_cap = max(cap, REVERSE_MIN) if lateral_ok else cap
        new, hits = cur, {}
        for key in SPEED_KEYS:
            original = _first_speed(base, key)
            if original is None:
                continue                    # 这个文件没有这个键，别凭空加
            limit = cap
            if key == "vy_max":
                limit = lateral_cap
            elif key == "max_reverse_vel":
                limit = reverse_cap
            new = _set_speed(new, key, min(original, limit))
            current = _first_speed(new, key)
            if current is not None:
                hits[key] = round(current, 3)
        # 倒车方向单独处理：值本身是负的，往 0 靠（也就是往 -vx 靠）才是限速。
        for key in NEG_SPEED_KEYS:
            original = _first_speed(base, key)
            if original is None or original >= 0:
                continue                    # 本来就是 0（官方默认不许倒车）就别动
            limit = lateral_cap if key == "vy_min" else reverse_cap
            new = _set_speed(new, key, max(original, -limit))
            current = _first_speed(new, key)
            if current is not None:
                hits[key] = round(current, 3)

        # 数组写法 max_velocities: [vx, vy, wz]，只压前两个（线速度）
        arr = re.search(r"(?m)^([ \t]*max_velocities:[ \t]*)\[([^\]]+)\]", base)
        if arr:
            base_parts = [part.strip() for part in arr.group(2).split(",")]
            caps = [min(float(part), lateral_cap if index == 1 else cap)
                    if index < 2 else None
                    for index, part in enumerate(base_parts)]

            def repl(match):
                parts = [part.strip() for part in match.group(2).split(",")]
                merged = []
                for index, part in enumerate(parts):
                    if index < len(caps) and caps[index] is not None:
                        merged.append("%.3f" % caps[index])
                    else:
                        merged.append(part)
                return "%s[%s]" % (match.group(1), ", ".join(merged))

            new = re.sub(r"(?m)^([ \t]*max_velocities:[ \t]*)\[([^\]]+)\]",
                         repl, new, count=1)
            hits["max_velocities"] = True

        if new != cur:
            bak = path + ".nav_hmi.bak"
            try:
                if not os.path.exists(bak):
                    open(bak, "w").write(cur)
                open(path, "w").write(new)
                touched.append(path)
            except OSError as exc:
                _trace("nav_speed write fail %s: %s" % (path, exc))
        if hits:
            detail[os.path.basename(path)] = hits

    _trace("nav_speed vx=%.2f touched=%s detail=%s"
           % (vx, [os.path.basename(item) for item in touched], detail))
    return touched, detail


# 只认"容差"这一类的键。以前是整文件从 .nav_hmi.bak 还原，
# 结果任何人后来改这些文件的别的项（比如厂家让关的 enable_3d）都会被悄悄冲掉。
_TOL_LINE = re.compile(r"(?m)^(\s*)([A-Za-z0-9_.]*tolerance[A-Za-z0-9_.]*)(\s*:\s*)([^\n#]*)(.*)$")


def _tolerance_values(text):
    return {m.group(2): m.group(4).strip() for m in _TOL_LINE.finditer(text)}


def _restore_tolerances(text, official):
    """把 text 里容差的值换回 official 的官方值，其余原样保留。"""
    def sub(match):
        official_value = official.get(match.group(2))
        if official_value is None or official_value == match.group(4).strip():
            return match.group(0)
        return "%s%s%s%s%s" % (match.group(1), match.group(2), match.group(3),
                               official_value, match.group(5))
    return _TOL_LINE.sub(sub, text)


def _restore_goal_tolerance_files():
    """恢复官方到点容差（勿再写成自动停半径）。稳定约 1.5cm，控制器约 5cm。

    **只还原容差这一类的键，不再整文件覆盖**：这些文件里还有
    enable_3d / collision_max_wait_time_ms 之类厂家后来让我们改的项，
    整文件还原会把它们一起冲掉，而且不报错。
    """
    touched = []
    for path in config.GOAL_TOL_FILES:
        bak = path + ".nav_hmi.bak"
        try:
            if not os.path.exists(bak):
                continue
            official = _tolerance_values(open(bak).read())
            cur = open(path).read() if os.path.exists(path) else ""
            new = _restore_tolerances(cur, official)
            if new != cur:
                open(path, "w").write(new)
                touched.append(path)
        except OSError as exc:
            _trace("goal_tol restore fail %s: %s" % (path, exc))
    state._goal_tol_restored = True
    if touched:
        _trace("goal_tol restored official files=%s" % touched)
    else:
        _trace("goal_tol already official")
    return touched


_load_nav_speed()
_load_micro()

# 启动时把限速（含末端对齐）重新压一遍：厂家升级/还原配置后不会悄悄变回 1.0 m/s。
# 只往下限、幂等，值已经对就不写文件；导航进程下次重启才读，这里不发重启。
try:
    _apply_nav_speed_files(state._nav_speed["vx"])
except Exception as exc:                    # 文件不存在/只读都别影响服务启动
    _trace("nav_speed startup apply fail err=%s" % exc)
