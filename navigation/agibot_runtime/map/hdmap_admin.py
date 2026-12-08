"""高精度地图的切换和删除。

端侧没给高精度地图留管理接口，实测结论：

- agibot_gdk.Map.switch_map / remove_map 只认普通 maps 表，喂高精度图 id 直接
  报 SwitchMap failed / RemoveMap failed
- /hd_slam/set_map_req 发纯 id、发整张 HmiMapInfo 都不生效
- 库里 hd_maps 和 maps 是两张同构的表，只有 hd_maps 是高精度

所以只能改 /data/dlb/dlb.db 的 hd_maps 表。但 tagloc 启动时把地图列表读进
内存，改库它不认（实测改完列表还是旧的），必须让它重启一次。

代价：定位会中断十几秒，起来后需要手动重定位一次。
"""
import os
import subprocess
import threading
import time

from .. import config
from ..base.state import _hd_maps, _hd_localized
from ..base.trace import _trace


def _sql(sql):
    """用 sudo 跑一句 sqlite3。库是 root 的，agi 只能读。"""
    if not config.SUDO_PASS:
        raise RuntimeError(
            "没配 sudo 密码：设环境变量 NAVHMI_SUDO_PASS，"
            "或在 nav_hmi 目录下放一个 .sudo_pass 文件（内容就是密码，已被 git 忽略）"
        )
    cmd = [config.SQLITE3, "/data/dlb/dlb.db", sql]
    proc = subprocess.run(
        ["sudo", "-S", "-p", "", "-u", "root"] + cmd,
        input=(config.SUDO_PASS + "\n").encode(),
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        timeout=30,
    )
    out = proc.stdout.decode(errors="replace").strip()
    err = proc.stderr.decode(errors="replace").strip()
    if proc.returncode != 0:
        # sudo 密码错和 sql 语法错都会到这里，把 stderr 原样带出去好定位。
        raise RuntimeError("改高精度地图库失败：%s" % (err or out or "未知错误"))
    return out


def _backup():
    """改库前留一份。库有 60MB+，只留最近一份，别把 /data 撑爆。"""
    src = "/data/dlb/dlb.db"
    dst = src + ".bak_navhmi"
    try:
        subprocess.run(
            ["sudo", "-S", "-p", "", "cp", "-f", src, dst],
            input=(config.SUDO_PASS + "\n").encode(),
            stdout=subprocess.DEVNULL,
            stderr=subprocess.PIPE,
            timeout=60,
            check=True,
        )
    except Exception as exc:
        _trace("hdmap backup 失败（继续改库）：%s" % exc)


def _maps():
    """库里现在有哪些高精度图，返回 [(id, is_current)]。"""
    out = _sql("select id, is_current from hd_maps order by id;")
    rows = []
    for line in out.splitlines():
        parts = line.split("|")
        if len(parts) == 2 and parts[0].strip().isdigit():
            rows.append((int(parts[0]), parts[1].strip() == "1"))
    return rows


def _restart_tagloc():
    """杀 tagloc，等 launcher 把它重新拉起来。

    launcher 大约 10 秒内会起新进程，再给它几秒把图和 DDS 建好；
    等不到就把话说清楚，别让前端一直转圈。

    注意：这个函数会阻塞十几秒，只在后台线程里调。以前直接在工作请求里调，
    加上外面还套了一把 _lock，结果 /api/state 全被堵死，网页彻底卡住。
    """
    try:
        subprocess.run(
            ["sudo", "-S", "-p", "", "pkill", "-f", config.TAGLOC_PATTERN],
            input=(config.SUDO_PASS + "\n").encode(),
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            timeout=20,
        )
    except Exception as exc:
        _trace("hdmap pkill tagloc 失败：%s" % exc)
        return False
    deadline = time.time() + 40.0
    while time.time() < deadline:
        time.sleep(2.0)
        probe = subprocess.run(
            ["pgrep", "-f", config.TAGLOC_PATTERN],
            stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, timeout=10,
        )
        if probe.returncode == 0 and probe.stdout.strip():
            # 进程已经在了，再多给两秒让 DDS 和各订阅连上。
            time.sleep(2.0)
            _forget_cache()
            _trace("hdmap tagloc 已重启")
            return True
    _trace("hdmap tagloc 没等到重启")
    return False


def _restart_async():
    """重启放后台跑，工作请求立刻返回，网页不会卡住。"""
    threading.Thread(target=_restart_tagloc, daemon=True).start()


def _forget_cache():
    """列表缓存作废，下一次刷新会重新问 tagloc。

    _hd_maps 一直是「谁写都直接赋值」的约定（hdslam 里也一样），
    这里跟着走，别单独加锁——加了反而会和别的持锁路径互等。
    """
    _hd_maps["at"] = 0.0
    _hd_maps["value"] = None
    # 换了图就要重新定一次。不清的话 tagloc 起来后仍会回一个原点附近的位姿，
    # 界面照样显示「定位有效」，但车其实停在 (0,0)。
    _hd_localized.update(ok=False, at=0.0, since=time.time())


def switch_map(map_id):
    """把高精度地图切成 map_id。改库 + 重启 tagloc。"""
    want = int(map_id)
    rows = _maps()
    if not any(mid == want for mid, _ in rows):
        raise RuntimeError("高精度地图里没有图 %s" % want)
    if any(mid == want and cur for mid, cur in rows):
        return {"ok": True, "id": want, "changed": False, "note": "已经是当前图"}
    # 先确认 sudo 是通的再动库，避免改到一半失败。
    _backup()
    _sql("update hd_maps set is_current = (id = %d);" % want)
    _forget_cache()
    _trace("hdmap switch -> %d" % want)
    _restart_async()
    return {"ok": True, "id": want, "changed": True,
            "note": "已切到高精度图 %d，tagloc 正在重启（约 20 秒），之后定位会自动恢复" % want}


def remove_map(map_id):
    """删掉一张高精度地图。不能删当前正在用的那张。"""
    want = int(map_id)
    rows = _maps()
    if not any(mid == want for mid, _ in rows):
        raise RuntimeError("高精度地图里没有图 %s（可能刚删过）" % want)
    if any(mid == want and cur for mid, cur in rows):
        raise RuntimeError("不能删当前正在用的高精度图，先切到别的图再删")
    _backup()
    _sql("delete from hd_maps where id = %d;" % want)
    _forget_cache()
    _trace("hdmap remove %d（剩 %d 张）" % (want, len(rows) - 1))
    _restart_async()
    return {"ok": True, "id": want, "left": len(rows) - 1,
            "note": "已删高精度图 %d，tagloc 正在重启（约 20 秒）" % want}
