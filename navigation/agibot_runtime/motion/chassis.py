"""底盘：网页遥控、底盘任务状态、停车。

GDK 的遥控是"请求底盘控制权 + 持续下发速度"，网页 50ms 发一次；
超过 0.5s 没新指令就自动发 0，防止断网后车一直跑。
"""
import time

import agibot_gdk

from .. import config

from ..base import state
from ..pose.frames import _advance, _chassis_restrict, _task
from ..base.geometry import _clamp
from ..base.state import _arrive, _retry, _teleop
from ..base.trace import _trace


def _twist(vx, vy, wz):
    twist = agibot_gdk.Twist()
    twist.linear.x = vx
    twist.linear.y = vy
    twist.linear.z = 0.0
    twist.angular.x = 0.0
    twist.angular.y = 0.0
    twist.angular.z = wz
    state._pnc.move_chassis(twist)


def _remote_running(task):
    return int(getattr(task, "type", 0) or 0) == 3 and int(getattr(task, "state", 0) or 0) in (1, 2, 3, 4, 5, 6)


def _remote_active(task):
    # type=3 state=2 才是正常接手中的遥控；state=6 是取消中/残留，cancel 和 request 都会失败。
    return int(getattr(task, "type", 0) or 0) == 3 and int(getattr(task, "state", 0) or 0) == 2


def _safe_cancel(task):
    tid = int(getattr(task, "id", 0) or 0)
    state_code = int(getattr(task, "state", 0) or 0)
    if tid <= 0:
        return False
    # GDK：仅 RUNNING/PAUSED 可取消。state=6 再 cancel 只会 CancelTask failed。
    if state_code not in (2, 3):
        _trace("cancel_task skip id=%s type=%s state=%s" % (
            tid, getattr(task, "type", None), state_code
        ))
        return False
    try:
        state._pnc.cancel_task(tid)
        return True
    except Exception as exc:
        _trace("cancel_task soft-fail id=%s type=%s state=%s err=%s" % (
            tid, getattr(task, "type", None), state_code, exc
        ))
        return False


def _take_chassis():
    state._pnc.request_chassis_control(0)
    _twist(0.0, 0.0, 0.0)


# 底盘仲裁器拒接控制权时的几种理由，翻成现场能照做的说法。
# 原文都是英文枚举，直接透出去没人看得懂（现场报过"切手动切不了"但不知道为什么）。
_CHASSIS_REJECT = (
    ("TRANSITIONING", "底盘正在切状态，等 1~2 秒再点手动"),
    ("LIMITED", "底盘处于受限运动状态（功率/节能模式、平板上的运动限制、或正在充电），先在平板解除限制再切手动"),
    ("E_STOP", "底盘急停没解除，先松开急停"),
    ("ESTOP", "底盘急停没解除，先松开急停"),
)


def _chassis_reject_hint(exc):
    """把 `RequestChassisControl failed, reason: ...` 转成能照做的提示。

    GDK 只在 C++ 层把 `reason: rejected by arbitrator: motion state LIMITED`
    打到 stderr，Python 异常字符串里只有 `RequestChassisControl failed`。
    所以匹配不到关键字时，直接查一次底盘运动控制状态，把能查到的原因带上，
    别再用"底盘没交出控制权"这种现场照着做不了的句子。
    """
    raw = str(exc or "")
    for key, hint in _CHASSIS_REJECT:
        if key in raw.upper():
            return hint
    detail = ""
    try:
        status = _chassis_restrict() or {}
        code = int(status.get("error_code") or 0)
        msg = str(status.get("error_msg") or "").strip()
        if msg:
            detail = "底盘报：%s（code=%s）" % (msg, code)
        # 充电中是最常见、也最容易被忽略的一种：插着枪就没有控制权，
        # 而且 motion_control_status 的 error 是空的，只有电源状态说得清。
        if status.get("charging"):
            current = status.get("charge_current") or 0
            detail = ("充电中（充电枪插着，%.1fA）→ 拔掉充电枪再切手动" % float(current)
                      if current else "正在充电（充电枪插着）→ 拔掉充电枪再切手动")
        elif status.get("charge_plug"):
            detail = "充电枪还插着 → 拔掉充电枪再切手动"
        elif status.get("estop_pedal"):
            detail = "急停踏板没松开 → 松开急停再切手动"
    except Exception:
        detail = ""
    # 查到确定原因就直说，别再叠一句"常见原因是…"，现场看着更像猜的。
    if detail:
        return "底盘没交出控制权：%s" % detail
    # 电源、急停都正常，就排除了受限态，剩下的实际只有一种：
    # 仲裁器里还挂着一条没结束的任务占着底盘（2026-11-30 18:47 实测：
    # 仲裁器报 "task is running; task_owner=hmi"，但 pnc 侧任务表是 0/0/0，
    # 所以查任务表看不出来、也取消不掉，只有重启仲裁器才清得掉）。
    return ("底盘没交出控制权：电源和急停都正常，说明仲裁器里还挂着一条没结束的任务占着底盘。"
            "先在平板/远程端把正在跑的任务停掉再切手动；"
            "如果平板和远程都没在操作，那是残留任务 —— 重启仲裁器进程 arbitrator_runner 可清")


def _take_chassis_retry(tries=3, gap=0.6):
    """抢底盘控制权。仲裁器回 TRANSITIONING 时多试两下——那时车只是还在切
    上一单的状态，等半秒就好，让人再去点一次纯粹是折腾。"""
    last = None
    for i in range(tries):
        try:
            _take_chassis()
            return
        except Exception as exc:
            last = exc
            if "TRANSITIONING" not in str(exc or "").upper():
                break
            if i + 1 < tries:
                time.sleep(gap)
    raise last



def _arm_teleop():
    _teleop["enabled"] = True
    _teleop["last"] = time.time()
    _teleop["moving"] = False
    _teleop["vx"] = _teleop["vy"] = _teleop["wz"] = 0.0


def _rebuild_pnc(reason=""):
    """重建 GDK 的 Pnc 客户端。

    **导航进程一重启，旧 Pnc 句柄就永久失效**：之后每次 get_task_state() 都抛
    `GetTaskState failed`，而且**换个新 Pnc 实例也没用**——GDK 的服务发现/
    连接池是进程级的，缓存的还是那个死掉的导航实例（实测 2026-11-02 20:12，
    重建了 3 次照样失败）。所以这里只当轻量兜底，真正可靠的是 _restart_self()。
    """
    try:
        state._pnc = agibot_gdk.Pnc()
        _trace("pnc rebuilt %s" % reason)
        return True
    except Exception as exc:
        _trace("pnc rebuild fail %s err=%s" % (reason, exc))
        return False


_SELF_RESTART = {"at": 0.0}
# 任务状态连续失败的计时。dead_sec 取 10s：导航正常重启要 3~5s 才回状态，
# 留一倍余量，别把"正在重启"误判成"句柄死了"然后自己也重启一遍。
_TASK_FAIL = {"since": 0.0, "dead_sec": 10.0, "rebuild_at": 0.0}
# 故意杀 quark_navigation 之后：GDK 进程级服务发现还是旧句柄。
# 实测（2026-11-03）：probe 刚通，10s 内又 GetTaskState failed → 突然 self-restart，
# 网页卡在「正在连接」。这段时间内禁止 watchdog 自己判死。
_PNC_GRACE = {"until": 0.0}


def suppress_task_watchdog(sec=25.0, reason=""):
    """厂家导航正在/刚重启时，别把短暂的 GetTaskState 失败当成句柄永久死亡。"""
    _PNC_GRACE["until"] = time.time() + float(sec)
    _TASK_FAIL["since"] = 0.0
    _TASK_FAIL["rebuild_at"] = 0.0
    if reason:
        _trace("task watchdog suppress %.0fs %s" % (sec, reason))


def note_task(ok, msg=""):
    """句柄健康监测。**两条读路径都要调**：网页轮询（frames._task）和跑任务
    （chassis._task_state）。只在后者判死过，结果是空闲时网页一直 stale，
    用户以为程序卡了 —— 见 frames._task 里的注释。

    恢复分两级：
      · 每 3s 试一次重建 Pnc 实例（便宜；实测有时能救回来）
      · 连续失败超过 dead_sec 就重启整个进程（唯一确定有效的办法）

    **重建成功后必须清零**：否则"重建好了"也被当成"一直在失败"，3s 后又重建，
    最后还是会误判成死句柄把自己重启掉。
    """
    if ok:
        _TASK_FAIL["since"] = 0.0
        return
    # 避障/限速正在后台杀导航：失败是预期，别叠一次 self-restart。
    try:
        from . import avoid
        if avoid.restart_state().get("busy"):
            return
    except Exception:
        pass
    now = time.time()
    if now < _PNC_GRACE["until"]:
        return
    if _TASK_FAIL["since"] <= 0:
        _TASK_FAIL["since"] = now
    if now - _TASK_FAIL["rebuild_at"] > 3.0:
        _TASK_FAIL["rebuild_at"] = now
        if _rebuild_pnc("task_state fail: %s" % msg):
            # 重建后立刻验一次：通了就说明救回来了，计时清零，别继续往"死"上算。
            try:
                state._pnc.get_task_state()
                _TASK_FAIL["since"] = 0.0
                _trace("pnc rebuild ok（句柄恢复）")
                return
            except Exception:
                pass
    if now - _TASK_FAIL["since"] > _TASK_FAIL["dead_sec"]:
        waited = _TASK_FAIL["dead_sec"]
        _TASK_FAIL["since"] = 0.0
        _TASK_FAIL["rebuild_at"] = 0.0
        _restart_async("task_state dead %.0fs: %s" % (waited, msg))


def probe_after_nav_restart(reason=""):
    """厂家导航刚换进程后：不要信「探通一次」。

    实测 probe 刚 ok，十秒内又 GetTaskState failed，用户导航一点就卡死，
    然后网页掉成「正在连接」。GDK 没有进程内重置，**唯一稳的是立刻自重启**。
    """
    suppress_task_watchdog(20.0, "after pnc restart %s" % reason)
    _rebuild_pnc("pre-self-restart %s" % reason)
    _trace("pnc restarted %s -> 立刻自重启控制台（不信短暂 probe）" % reason)
    _restart_async("nav restarted: %s" % reason)
    return False


def _restart_async(reason=""):
    """在后台线程里重启自己。

    不能在调用线程里 execv：那个线程多半正在回一个 HTTP 请求（/api/state），
    就地 execv 会把响应吞掉，前端连"服务重启了"都看不到。先让当前请求写完再走。
    """
    import threading

    def _go():
        time.sleep(0.3)
        _restart_self(reason)

    try:
        threading.Thread(target=_go, name="self-restart", daemon=True).start()
    except Exception as exc:
        _trace("self-restart thread fail err=%s" % exc)


def _best_effort_release(reason=""):
    """自重启前尽力把底盘控制权交回去。

    握着控制权直接 execv，仲裁器里那条遥控任务会永远停在 RUNNING：
    2026-11-30 18:47 就是这么把车锁死的 —— 之后去点/切手动全被
    "task is running; task_owner=..." 拒掉，而 pnc 侧任务表已经是 0/0/0
    （既查不出来也取消不掉），最后重启 arbitrator_runner 才清掉。
    """
    if not _teleop.get("enabled"):
        return
    _teleop["enabled"] = False
    _teleop["moving"] = False
    try:
        task = state._pnc.get_task_state()
        _safe_cancel(task)
        _trace("pre-restart release %s task=%s/%s/%s" % (
            reason, getattr(task, "id", None),
            getattr(task, "type", None), getattr(task, "state", None),
        ))
    except Exception as exc:
        _trace("pre-restart release fail %s err=%s" % (reason, exc))


def _restart_self(reason=""):
    """原地重启导航进程（execv），彻底重建整个 GDK 上下文。

    为什么要动这么大：GDK 没有 deinit/重置接口，gdk_init() 也只在启动时调一次。
    句柄一坏，进程内怎么重试都没救，唯一确定有效的办法就是换一个进程——
    以前就是这么干的（人手动 `./up.sh`），这里只是自动化，最多等 5 秒。
    execv 不换 pid，`navigation.sh` 的 pid 文件仍然有效；网页断线重连即可。
    """
    import os
    import sys
    now = time.time()
    # 防抖：一次失败可能连续触发，5 秒内只重启一次，别把进程重启成循环。
    if now - _SELF_RESTART["at"] < 5.0:
        return False
    _SELF_RESTART["at"] = now
    _best_effort_release(reason)
    _trace("nav_hmi self-restart %s" % reason)
    try:
        sys.stdout.flush()
        sys.stderr.flush()
    except Exception:
        pass
    _execv_no_fd_leak()
    try:
        # 必须保留 -m navigation：navigation.sh 的 status/stop 靠 pgrep -f '-m navigation'
        # 认进程。改成 [python, __main__.py] 也能跑，但那样 stop 就找不到它了。
        os.execv(sys.executable, [sys.executable, "-m", "navigation"] + list(sys.argv[1:]))
        return True
    except Exception as exc:
        _trace("self-restart fail err=%s" % exc)
        return False


def _execv_no_fd_leak():
    """execv 前把 fd 3 以上全部设成 close-on-exec。

    execv 换的是进程映像，监听 socket 会跟着继承过去（http_server._bind 给
    uvicorn 显式 set_inheritable(True)）。新映像再 bind 同一个端口就是
    Errno 98，进程直接退出 —— 现场表现是 GDK 句柄一坏、自重启一次，网页和
    :8001 就全没了，而且 pid 不变（execv 不换 pid），看起来像"自己挂了"。

    stdin/stdout/stderr 留着，日志还能写。GDK/DDS 那些 fd 反正要重建，一起关。
    """
    import os

    try:
        fds = [int(name) for name in os.listdir("/proc/self/fd")]
    except OSError:
        fds = list(range(3, 4096))
    for fd in fds:
        if fd <= 2:
            continue
        try:
            os.set_inheritable(fd, False)
        except OSError:
            continue


def _task_state():
    """取任务状态，容忍 GDK 的瞬时失败。

    `GetTaskState failed` 有两种：
      · 偶发失败 —— 重发一次就好；
      · 句柄失效 —— 导航被重启过，**永远失败**，换 Pnc 实例也没用。
    以前一律重试，于是句柄失效时白重试 6 次还是抛，上层只能干等；现场表现是
    网页任务状态一直 stale、不接新目标、也不接管底盘，看着像"车动不了了"。

    现在分两级：重试几次仍失败 → 重建一次；**连续失败超过 DEAD_SEC 秒** →
    判定句柄已死，重启整个进程（见 _restart_self）。用"持续时长"而不是
    "连续次数"来判断，是因为导航正常重启也要 3~5 秒拿不到状态，那个不该重启。
    判定逻辑和网页轮询共用 note_task()。
    """
    last = None
    for attempt in range(6):
        try:
            task = state._pnc.get_task_state()
            note_task(True)
            return task
        except Exception as exc:
            last = exc
            msg = str(exc)
            if "GetTaskState" not in msg and "Broken promise" not in msg and "future_error" not in msg:
                raise
            if attempt == 3 and _rebuild_pnc("task_state retry"):
                continue
            time.sleep(0.15)
    note_task(False, str(last))
    raise last


def _wait_task(pred, seconds=3.0, step=0.2):
    deadline = time.time() + seconds
    task = _task_state()
    while time.time() < deadline:
        if pred(task):
            return task
        time.sleep(step)
        try:
            task = _task_state()
        except Exception as exc:
            _trace("wait_task give up err=%s" % exc)
            return task
    return task


def _release_remote_for_nav():
    """去点前才取消遥控。退出手动不再 cancel，避免卡在 state=6 取消中。"""
    task = _task_state()
    if not _remote_running(task) and int(getattr(task, "type", 0) or 0) != 3:
        return task
    state_code = int(getattr(task, "state", 0) or 0)
    if state_code == 6:
        task = _wait_task(lambda t: int(getattr(t, "state", 0) or 0) != 6, seconds=5.0)
        state_code = int(getattr(task, "state", 0) or 0)
        if state_code == 6:
            raise RuntimeError("底盘还在取消中，稍等几秒或在平板停一次任务")
    if _remote_active(task) or state_code in (2, 3):
        _safe_cancel(task)
        task = _wait_task(
            lambda t: int(getattr(t, "state", 0) or 0) in (0, 7, 8, 9)
            or not _remote_running(t),
            seconds=4.0,
        )
    if int(getattr(task, "type", 0) or 0) == 3 and int(getattr(task, "state", 0) or 0) == 6:
        raise RuntimeError("遥控取消超时，稍后再去点，或在平板结束任务")
    return task


def _teleop_enable():
    task = _task_state()
    state_code = int(getattr(task, "state", 0) or 0)
    if state_code in (1, 2, 3, 4, 5, 6) and not _remote_running(task):
        raise RuntimeError(
            "导航任务还在进行（type=%s state=%s），先停掉再切手动"
            % (getattr(task, "type", None), state_code)
        )
    # 取消中：等它结束；假启用只会让按键看起来成功车却不动。
    if int(getattr(task, "type", 0) or 0) == 3 and state_code == 6:
        task = _wait_task(lambda t: int(getattr(t, "state", 0) or 0) != 6, seconds=5.0)
        state_code = int(getattr(task, "state", 0) or 0)
        if int(getattr(task, "type", 0) or 0) == 3 and state_code == 6:
            raise RuntimeError("底盘卡在取消中，稍等或在平板结束任务后再切手动")
    if _remote_active(task):
        _arm_teleop()
        return {"enabled": True}
    if not _remote_active(task):
        try:
            _take_chassis_retry()
        except Exception as exc:
            _trace(
                "take chassis fail err=%s task=%s/%s/%s"
                % (exc, getattr(task, "id", None), getattr(task, "type", None), getattr(task, "state", None))
            )
            raise RuntimeError("切手动失败：%s" % _chassis_reject_hint(exc)) from exc
    _arm_teleop()
    return {"enabled": True}


def _teleop_disable():
    # 先停网页遥控，再尽量 cancel 底盘远程任务；失败也保持 enabled=False，避免"看起来退出了其实还在手动"。
    _teleop["enabled"] = False
    _teleop["moving"] = False
    try:
        _twist(0.0, 0.0, 0.0)
    except Exception as exc:
        _trace("teleop disable twist fail err=%s" % exc)
    released = True
    warn = None
    try:
        task = _task_state()
        state_code = int(getattr(task, "state", 0) or 0)
        if int(getattr(task, "type", 0) or 0) == 3 and state_code in (2, 3):
            _safe_cancel(task)
            task = _wait_task(
                lambda t: int(getattr(t, "type", 0) or 0) != 3
                or int(getattr(t, "state", 0) or 0) in (0, 7, 8, 9),
                seconds=2.0,
            )
            # cancel 会整单失败（2026-11-30 18:48 就是这样把遥控任务留在 RUNNING，
            # 之后去点、切手动全被仲裁器拒掉）。再补一次，多数第二下就成。
            if _remote_active(task):
                _trace(
                    "teleop disable cancel retry id=%s state=%s"
                    % (getattr(task, "id", None), getattr(task, "state", None))
                )
                _safe_cancel(task)
                task = _wait_task(
                    lambda t: int(getattr(t, "type", 0) or 0) != 3
                    or int(getattr(t, "state", 0) or 0) in (0, 7, 8, 9),
                    seconds=2.0,
                )
        state_code = int(getattr(task, "state", 0) or 0)
        if int(getattr(task, "type", 0) or 0) == 3 and state_code in (1, 2, 3, 4, 5, 6):
            released = False
            if state_code == 6:
                warn = "已退出网页手动；底盘还在取消遥控，请稍等"
            else:
                # 别只说"没释放干净"——现场要知道下一步点什么。
                warn = ("已退出网页手动；底盘遥控任务取消失败（id=%s），"
                        "再点一次「退出手动」；还不行就重启仲裁器 arbitrator_runner"
                        % getattr(task, "id", None))
            _trace(
                "teleop disable chassis still remote id=%s state=%s"
                % (getattr(task, "id", None), state_code)
            )
    except Exception as exc:
        released = False
        warn = "已退出网页手动；释放底盘时出错"
        _trace("teleop disable cancel err=%s" % exc)
    out = {"enabled": False, "chassis_released": released}
    if warn:
        out["warn"] = warn
    return out


def _teleop_twist(vx, vy, wz):
    if not _teleop["enabled"]:
        raise RuntimeError("还没有切手动")
    vx, vy, wz = _clamp(vx, config.LIN_MAX), _clamp(vy, config.VY_MAX), _clamp(wz, config.ANG_MAX)
    try:
        _twist(vx, vy, wz)
    except Exception as exc:
        # 中途丢控制权时再抢一次；request 失败就直接重发速度。
        _trace("twist fail, reclaim chassis err=%s" % exc)
        try:
            _take_chassis()
        except Exception as reclaim_exc:
            _trace("reclaim chassis fail err=%s" % reclaim_exc)
        _twist(vx, vy, wz)
    _advance(vx, vy, wz)
    _teleop["last"] = time.time()
    _teleop["moving"] = abs(vx) + abs(vy) + abs(wz) > 1e-6
    _teleop["vx"], _teleop["vy"], _teleop["wz"] = vx, vy, wz
    if (vx, vy, wz) != _teleop.get("logged"):
        _teleop["logged"] = (vx, vy, wz)
        _trace("cmd vx=%.3f vy=%.3f wz=%.3f" % (vx, vy, wz))
    return {"enabled": True, "vx": vx, "vy": vy, "wz": wz}


def _teleop_stop():
    if _teleop["enabled"]:
        try:
            _twist(0.0, 0.0, 0.0)
        except Exception as exc:
            _trace("teleop stop twist fail err=%s" % exc)
    _teleop["moving"] = False
    _teleop["last"] = time.time()
    return {"enabled": _teleop["enabled"], "vx": 0.0, "vy": 0.0, "wz": 0.0}


_TELEOP_PUMP_HZ = 20.0


def _teleop_pump():
    """按固定 20Hz 把最近一次遥控指令下发给底盘。

    前端每 50ms 一发的 HTTP 往返要过 WiFi，实测抖动 p90 200ms、偶尔 900ms。
    以前网络卡一帧，车就跟着停一下再起步；把下发节奏挪到后端后，只要有一帧
    到达，"按住方向键"就是连续平滑的运动，微调也不会一跳一跳。
    """
    period = 1.0 / _TELEOP_PUMP_HZ
    while True:
        time.sleep(period)
        with state._lock:
            if not state._ready or not _teleop["enabled"] or not _teleop["moving"]:
                continue
            # 断网了就别再补发，交给 _teleop_watch 停车。
            if time.time() - _teleop["last"] >= 0.7:
                continue
            vx = float(_teleop.get("vx", 0.0))
            vy = float(_teleop.get("vy", 0.0))
            wz = float(_teleop.get("wz", 0.0))
            if abs(vx) + abs(vy) + abs(wz) < 1e-9:
                continue
            try:
                _twist(vx, vy, wz)
            except Exception as exc:
                print("teleop pump failed: %s" % exc, flush=True)


def _teleop_watch():
    while True:
        time.sleep(0.1)
        with state._lock:
            if not state._ready or not _teleop["enabled"] or not _teleop["moving"]:
                continue
            # 前端 50ms 连发，但网络抖动 + 一次 GDK 卡顿会偶尔挤到 0.5s 以上，
            # 原来的阈值太紧，车会自己刹一下再起步，看着就是"一顿一顿"。
            if time.time() - _teleop["last"] < 0.7:
                continue
            try:
                _twist(0.0, 0.0, 0.0)
            except Exception as exc:
                print("teleop stop failed: %s" % exc, flush=True)
            _teleop["moving"] = False


def teleop_state():
    return {"enabled": bool(_teleop.get("enabled")), "moving": bool(_teleop.get("moving"))}


def teleop(op, body):
    if op == "enable":
        return _teleop_enable()
    if op == "twist":
        return _teleop_twist(body.get("vx", 0), body.get("vy", 0), body.get("wz", 0))
    if op == "stop":
        return _teleop_stop()
    if op == "disable":
        return _teleop_disable()
    raise RuntimeError("unknown op")


# ---------------------------------------------------------------- 停车
def _nav_stop():
    _arrive["gen"] += 1
    _arrive["goal"] = None
    # 被挡住时的后台重试也得停，否则"停下"之后它还会每 3s 把车重新发出去。
    _retry["gen"] += 1
    task = _task_state()
    if _remote_running(task):
        raise RuntimeError("这是手动遥控，用退出手动停下")
    if task.state in (1, 2, 3, 4, 5, 6):
        _safe_cancel(task)
    return _task()
