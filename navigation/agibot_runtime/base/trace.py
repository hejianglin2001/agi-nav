"""日志：实时痕写 /tmp（高频，含轮询），历史日志按天写 logs/。"""
import os
import time

from .. import config

_levels = {}


def _history_path():
    try:
        os.makedirs(config.LOG_DIR, exist_ok=True)
    except OSError:
        pass
    return os.path.join(config.LOG_DIR, "nav_hmi_%s.log" % time.strftime("%Y%m%d"))


def _trace(msg, history=True):
    """history=True 写入 logs/ 按天保存，方便事后查去点/打点。"""
    line = "%s %s\n" % (time.strftime("%Y-%m-%d %H:%M:%S"), msg)
    try:
        with open(config.TRACE_FILE, "a") as handle:
            handle.write(line)
    except OSError:
        pass
    if history:
        try:
            with open(_history_path(), "a") as handle:
                handle.write(line)
        except OSError:
            pass
    print(line, end="", flush=True)


def _read_lines(path):
    try:
        with open(path) as handle:
            return handle.read().splitlines()
    except OSError:
        return []


def read_logs(limit=300):
    """读今天的历史事件日志，给网页排查用。"""
    path = _history_path()
    limit = max(20, min(int(limit or 300), 2000))
    lines = _read_lines(path)
    # 若今天很少，补昨天
    if len(lines) < limit:
        yday = time.strftime("%Y%m%d", time.localtime(time.time() - 86400))
        prev = os.path.join(config.LOG_DIR, "nav_hmi_%s.log" % yday)
        lines = _read_lines(prev) + lines
    return {
        "ok": True,
        "path": path,
        "dir": config.LOG_DIR,
        "lines": lines[-limit:],
    }
