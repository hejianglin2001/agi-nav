"""导航能力进程入口：一条命令开 :8001。"""

from __future__ import annotations

import argparse
import logging
import os
import threading
from typing import Any, Dict, List, Optional

from navigation.config import load_config
from navigation.http_app import create_app
from navigation.http_server import UvicornHttpServer
from navigation.ros_face import RosStatusBridge
from navigation.service import NavigationService
from navigation.request_store import with_runtime_store

LOGGER = logging.getLogger(__name__)


class NavigationApp:
    def __init__(self, config: Dict[str, Any]) -> None:
        self.config = config
        self.service = NavigationService(with_runtime_store(config))
        http_cfg = config.get("http") or {}
        self.host = str(http_cfg.get("host") or "0.0.0.0")
        self.api = create_app(self.service)
        self._http: Optional[UvicornHttpServer] = None
        self._agibot_web = None

    def serve_forever(self) -> None:
        self._start_agibot_web()
        LOGGER.info(
            "navigation started: adapter=%s http://%s:%s docs=/docs",
            self.config.get("adapter") or "agibot",
            self.host,
            self.port,
        )
        try:
            self._http = UvicornHttpServer(self.api, host=self.host, port=self.port)
            self._http.serve_forever()
        finally:
            if self._agibot_web is not None:
                self._stop_agibot_web()
                self._ros.stop()
            self.service.close()
            close = getattr(self.service.adapter, "close", None)
            if callable(close):
                close()
            LOGGER.info("navigation stopped")

    def _stop_agibot_web(self) -> None:
        server = self._agibot_web
        self._agibot_web = None
        if server is None:
            return
        try:
            server.shutdown()
        finally:
            # shutdown() 只让 serve_forever() 退出，不关监听 socket。
            # 少了 server_close()，8877 会一直占着端口，看着像"停不干净"。
            server.server_close()

    def _start_agibot_web(self) -> None:
        """智元自带网页（8877）。必须和 nav 同进程：GDK 一个进程只能 init 一次。

        关掉它不影响 :8001 的任何接口，只是现场没有建图/重定位页面。
        """
        if str(self.config.get("adapter") or "").strip().lower() != "agibot":
            return
        agi = self.config.get("agibot") if isinstance(self.config.get("agibot"), dict) else {}
        web = agi.get("web") if isinstance(agi.get("web"), dict) else {}
        if web.get("enabled", True) is False:
            LOGGER.info("agibot web page disabled by config")
            return
        try:
            from navigation.agibot_runtime import webapp

            self._agibot_web = webapp.start_background(
                host=str(web.get("host") or ""),
                port=int(web.get("port") or 0),
            )
            LOGGER.info("agibot web page started: %s:%s", self._agibot_web.server_address[0],
                        self._agibot_web.server_address[1])
            # 主动预热 GDK：以前是等网页第一次 /api/state 才懒加载，那一次请求会一直
            # 挂到初始化结束（实测 8s），页面就卡在"正在连接"。这里提前在后台起，
            # 用户打开网页时多半已经 ready，最差也只是看到"导航正在启动"。
            threading.Thread(target=self._warm_gdk, name="gdk-warmup", daemon=True).start()
        except Exception:
            LOGGER.exception("agibot web page failed to start")
            self._agibot_web = None

    def _warm_gdk(self) -> None:
        """后台把 GDK 初始化提前跑掉，省掉网页首次打开时那几秒空窗。

        失败不抛：真正的错误仍由 /api/state 那边报（这里只是预热）。
        """
        try:
            from navigation.agibot_runtime import runtime as rt

            rt.init()
        except Exception:
            LOGGER.warning("gdk warmup failed (稍后首次请求会再试)", exc_info=True)

def _parse_cpus(text: str) -> List[int]:
    """'1-2' / '1,2' / '3' → [1, 2] / [3]。写错的直接抛 ValueError。"""
    cpus: List[int] = []
    for part in str(text or "").split(","):
        part = part.strip()
        if not part:
            continue
        if "-" in part:
            low, high = part.split("-", 1)
            cpus.extend(range(int(low), int(high) + 1))
        else:
            cpus.append(int(part))
    return sorted(set(cpus))


def _cpus_text(cpus) -> str:
    """[1, 2] → '1-2'。日志里好认。"""
    values = sorted(set(int(c) for c in cpus))
    if not values:
        return "-"
    spans, start, prev = [], values[0], values[0]
    for value in values[1:]:
        if value == prev + 1:
            prev = value
            continue
        spans.append((start, prev))
        start = prev = value
    spans.append((start, prev))
    return ",".join(str(a) if a == b else "%d-%d" % (a, b) for a, b in spans)


def _pin_cpu(config: Dict[str, Any]) -> None:
    """把导航进程钉在指定核上（智元 G2 是 1-2）。

    主路径是 `g2-cpu-exec.sh` 把进程放进 perfguard 的 `termitech-navigation`
    cgroup；这里再钉一次，兜住两种现场踩过的情况：
      · 手敲 `python -m navigation`：进程落在 ssh 会话的 cgroup 里（11-13），
        和视觉/任务抢核，看起来就是"怎么又跑到 11-13 去了"；
      · 部署时 navigation.sh 被覆盖成裸 nohup，一样回到 11-13。

    配 `agibot.cpu` 才生效；设失败（cgroup cpuset 不含这些核）只告警不拦启动。
    """
    if str(config.get("adapter") or "").strip().lower() != "agibot":
        return
    agi = config.get("agibot") if isinstance(config.get("agibot"), dict) else {}
    spec = str(agi.get("cpu") or "").strip()
    if not spec:
        return
    if not hasattr(os, "sched_setaffinity"):
        return
    try:
        wanted = _parse_cpus(spec)
    except ValueError:
        LOGGER.warning("agibot.cpu=%r 不是合法的核列表，跳过绑定", spec)
        return
    if not wanted:
        return
    try:
        current = sorted(os.sched_getaffinity(0))
    except OSError:
        current = []
    LOGGER.info("cpu affinity: %s (want %s)", _cpus_text(current), spec)
    if current == wanted:
        return
    try:
        os.sched_setaffinity(0, wanted)
    except OSError as exc:
        LOGGER.warning(
            "cpu 绑定到 %s 失败（%s）：当前 cgroup 的 cpuset 不含这些核。"
            "用 navigation.sh 启动（它走 g2-cpu-exec.sh）而不是手敲 python -m navigation",
            spec, exc,
        )
        return
    LOGGER.info("cpu pinned to %s", spec)


def main(argv: Optional[list[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="Navigation capability")
    parser.add_argument("--config", default="", help="navigation JSON config path")
    parser.add_argument("--log-level", default="INFO")
    args = parser.parse_args(argv)
    level = getattr(logging, str(args.log_level or "INFO").upper(), logging.INFO)
    logging.basicConfig(level=level, format="%(asctime)s %(levelname)s %(name)s: %(message)s")
    config = load_config(args.config or None)
    _pin_cpu(config)
    LOGGER.info("navigation process starting")
    NavigationApp(config).serve_forever()
    return 0
