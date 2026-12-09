"""智元（AgiBot GDK）参数加载器：读 `config/agibot.yaml`，摊平成大写常量。

搬自 nav_hmi 的同名模块，只改了两处：
  · 参数文件位置：从 nav_hmi/config/navhmi.yaml 改成 nav 仓库的 config/agibot.yaml
  · "./xxx" 的基准目录：从 nav_hmi/ 改成 nav 仓库根目录（运行期文件落在 runtime/agibot/ 下）

其余规则不变：
  · "./xxx"   → 相对 nav 仓库根目录
  · "${NAME}" → 引用本文件里别的参数，保持单一来源
  · 环境变量 NAV_AGIBOT_CONFIG 可以指定另一份配置（测试/多机现场用）

改完必须重启 nav 才生效；`vendor.NAV_PARAM_FILES` 那几项要重启底盘导航进程。
"""
import os
import re
import shutil

import yaml

# ---------------------------------------------------------------- 路径
# 本文件在 navigation/agibot_runtime/config.py，往上三层才是 nav 仓库根。
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
CONFIG_PATH = os.environ.get("NAV_AGIBOT_CONFIG") or os.path.join(ROOT, "config", "agibot.yaml")

# ${NAME} 引用；只认大写常量名，避免和 yaml 里的普通文字打架
_REF = re.compile(r"\$\{([A-Z][A-Z0-9_]*)\}")


def _flatten(node, out, sections):
    """把嵌套 dict 摊平成 {常量名: 值}；分组名记到 sections 里备用。"""
    for key, value in node.items():
        if isinstance(value, dict):
            sections.append(key)
            _flatten(value, out, sections)
            continue
        if key in out:
            raise ValueError(
                "config/agibot.yaml 里 %s 定义了两次（分组 %s）" % (key, "/".join(sections))
            )
        out[key] = value


def _load():
    with open(CONFIG_PATH, encoding="utf-8") as handle:
        raw = yaml.safe_load(handle) or {}
    if not isinstance(raw, dict):
        raise ValueError("%s 必须是 YAML 映射（key: value）" % CONFIG_PATH)

    values, sections = {}, []
    _flatten(raw, values, sections)

    # ${NAME} 可能引用后面才定义的项，来回补几轮就都展开了（最多 5 层嵌套）
    for _ in range(5):
        dirty = False
        for name, value in values.items():
            new = _expand(value, values)
            if new != value:
                values[name] = new
                dirty = True
        if not dirty:
            break
    return values


def _expand(value, values):
    """递归展开 ${NAME} 和 "./" 相对路径。"""
    if isinstance(value, str):
        def sub(match):
            name = match.group(1)
            if name not in values:
                raise ValueError("config/agibot.yaml 引用了未定义的参数 ${%s}" % name)
            return str(values[name])
        text = _REF.sub(sub, value)
        if text.startswith("./"):
            return os.path.join(ROOT, text[2:])
        return text
    if isinstance(value, list):
        return [_expand(item, values) for item in value]
    return value


_values = _load()
globals().update(_values)


def _migrate_legacy_state():
    """把 nav_hmi 时代的运行期状态文件拷进 runtime/agibot/（只补缺，不覆盖）。

    这些文件换了目录就成了"丢失"，后果不是报错而是悄悄换个解释：
    点位坐标标记丢了 → 读点时退回按栅格猜 → 猜成 odom 就把目标镜像到原点另一侧
    （187 的点 2 实测偏 1m，用户以为是"图串了"）。
    放在 config 里执行，是因为 points/tuning 是导入即读盘的，必须比它们早。
    """
    legacy = globals().get("LEGACY_STATE_DIR")
    if not isinstance(legacy, str) or not os.path.isdir(legacy):
        return
    for name in ("POINTS_FRAME_FILE", "NAV_SPEED_FILE", "MICRO_FILE", "NAV_MODE_FILE"):
        dest = globals().get(name)
        if not isinstance(dest, str) or os.path.exists(dest):
            continue
        src = os.path.join(legacy, os.path.basename(dest))
        if not os.path.isfile(src):
            continue
        try:
            os.makedirs(os.path.dirname(dest), exist_ok=True)
            shutil.copyfile(src, dest)
        except OSError:
            continue
    # 点位名字的旁路文件和坐标标记放在同一目录，旧目录里有就补上，不覆盖。
    frame = globals().get("POINTS_FRAME_FILE")
    if isinstance(frame, str):
        dest = os.path.join(os.path.dirname(frame), "point_names.json")
        src = os.path.join(legacy, "point_names.json")
        if not os.path.exists(dest) and os.path.isfile(src):
            try:
                os.makedirs(os.path.dirname(dest), exist_ok=True)
                shutil.copyfile(src, dest)
            except OSError:
                pass
    # sudo 密码也一起搬。缺了它的后果是"避障/3D 开关点了没反应"：_restart_pnc()
    # 拿不到密码就起不了 sudo kill，配置改了但不生效，而且只在 trace 里留一行。
    if not os.path.exists(os.path.join(ROOT, ".sudo_pass")):
        src = os.path.join(legacy, ".sudo_pass")
        if os.path.isfile(src):
            try:
                shutil.copyfile(src, os.path.join(ROOT, ".sudo_pass"))
            except OSError:
                pass


_migrate_legacy_state()


def _sudo_pass():
    """机器人上 agi 的 sudo 密码就是登录密码。

    顺序：环境变量、config/agibot.yaml 的 SUDO_PASS、仓库根目录 .sudo_pass。
    """
    for name in ("NAVHMI_SUDO_PASS", "NAV_HMI_SUDO_PASS", "NAV_AGIBOT_SUDO_PASS"):
        value = os.environ.get(name)
        if value:
            return value
    value = str(_values.get("SUDO_PASS") or "").strip()
    if value:
        return value
    try:
        with open(os.path.join(ROOT, ".sudo_pass")) as handle:
            return handle.read().strip()
    except OSError:
        return ""


SUDO_PASS = _sudo_pass()
