"""GDK 初始化闸（单飞），以及"现在能不能碰 GDK"的判据。

**为什么要有这个文件。** 2026-11-04 现场："重启 nav 后网页一直在连接，要等半天"。
量出来是这样的（连续三次重启）：

    第 1 次：40s 内 /api/state 一次都没通过（进程再也起不来）
    第 2 次：首次可用 8.1s
    第 3 次：首次可用 8.3s

原因不是网页慢，而是 `_call()` 的第一句就是 `_init()`，而 `_init()` **没有互斥**：

  · 网页每 400ms 轮询一次 /api/state，每个请求是 ThreadingHTTPServer 的一个新线程；
  · 第一次请求进 `_init()` 里跑 `gdk_init()`，要好几秒；
  · 这几秒里后面几个轮询线程又各进一次 `_init()`，于是 **`gdk_init()` 被并发调用
    了好几次**。GDK 本来就不允许初始化两次（同一个进程里第二个实例会把第一个
    弄成 Broken promise），轻则整个初始化拖到 8s，重则永久卡死。

所以这里把初始化做成"只能有一个线程真的跑"，其余线程等它结束（等到就直接用结果，
不会自己再跑一遍）。纯同步原语，不碰 GDK，方便单测。
"""
import threading

from . import state

# 初始化互斥：抢到的那个线程负责真正跑 _init_once()。
_lock = threading.Lock()
# 初始化结束信号：等的人靠它醒。
_done = threading.Event()
# 等多久算"初始化卡住了"，由调用方决定（见 wait_timeout 参数）。
DEFAULT_WAIT_S = 30.0


def enter(wait_s=DEFAULT_WAIT_S):
    """申请初始化权。返回 True = 由你去跑 `_init_once()`；False = 别人在跑/已跑完。

    返回 False 时保证"要么已经 ready，要么已经失败"（除非等待超时）。
    """
    if state._ready or state._init_error:
        return False
    if _lock.acquire(blocking=False):
        # 抢到了。但可能在我抢到之前别人已经跑完了，这里再确认一次。
        if state._ready or state._init_error:
            _lock.release()
            return False
        _done.clear()
        return True
    # 别人正在跑：等它，不再并发第二个 gdk_init。
    _done.wait(timeout=float(wait_s))
    return False


def leave():
    """初始化结束（成功或失败都要调，否则等的人会一直挂着）。"""
    _done.set()
    try:
        _lock.release()
    except RuntimeError:
        # 没抢到锁却调了 leave()：说明调用方用错了，不该把整个进程带崩。
        pass


def busy():
    """有线程正在初始化吗（锁被别人拿着）。"""
    if state._ready or state._init_error:
        return False
    if _lock.acquire(blocking=False):
        _lock.release()
        return False
    return True


def usable():
    """现在能不能安全地调 GDK。

    `/api/state` 这类接口用它做"快速失败"：初始化没完成就直接回 503，
    别去抢主锁、别去调 GDK —— 那正是网页卡在"正在连接"的原因。
    """
    return bool(state._ready) or bool(state._init_error)
