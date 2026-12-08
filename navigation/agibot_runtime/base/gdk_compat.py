"""GDK 订阅回调的兜底补丁。

背景（2026-11-02 固件升级后实测）：GDK 从 8 月版开始，在 `dds.Node.subscriber_callback`
里收到空 payload 时**直接抛异常**：

    else:
        raise Exception("[python] subscriber_callback: proto_bytes is empty")

这个异常会从 Python 回调逃进 C++ 的 DDS 线程，触发
`terminate called after throwing an instance of 'std::runtime_error'`，整个进程直接死。
升级前那版 GDK 遇到空包是静默跳过的，所以我们一直没事。

两条都必须兜住，否则任何一条都能把进程打死：
  1. 空 payload —— 高频正常现象（subscribe 轮询没新数据），静默跳过；
  2. 我们自己的回调里抛出的任何异常 —— 记一行日志后跳过这一帧。

**不改厂家文件**：只在进程内替换这个方法，升级不会丢，也不影响别的程序。
"""
from . import trace as _trace_mod

_EMPTY = "proto_bytes is empty"
_patched = False


def patch_subscriber_guard():
    """把 Node.subscriber_callback 包一层，保证异常不逃进 C++。可重复调用。"""
    global _patched
    if _patched:
        return True
    try:
        from agibot_gdk.dds import Node
    except Exception as exc:                     # 没有 GDK 的环境（本机测试）直接放过
        print("gdk subscriber guard: skip (%s)" % exc, flush=True)
        return False
    if not hasattr(Node, "subscriber_callback"):
        # 测试用的 fakegdk 没有这个方法，不需要兜底
        return False

    original = Node.subscriber_callback

    def guarded(self, name):
        try:
            return original(self, name)
        except Exception as exc:
            text = str(exc)
            if _EMPTY in text:
                # 没新数据就走这条路，一秒几十次，绝不能打日志
                return 0
            try:
                _trace_mod._trace("gdk subscriber %s callback error: %s" % (name, text))
            except Exception:
                pass
            return 0

    Node.subscriber_callback = guarded
    _patched = True
    return True
