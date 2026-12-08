"""智元自带网页（默认 :8877）：搬自 nav_hmi/app.py，只保留网页 Handler。

nav 的 :8001 是对外唯一接口；这个页面只是现场调试/建图用的，和 :8001 跑在
同一个进程里，共用 runtime 的 GDK 主锁 —— GDK 不能 gdk_init 两次，起第二个
进程会直接把先起的那个弄崩（Broken promise）。

和 nav_hmi 的差别只有两处：
  · 不再起上游 :8001（api_v1），那套契约由 nav 的 NavigationService 接走了
  · 页面文件跟着本包走（agibot_runtime/web/），不依赖 nav_hmi 目录
"""
import json
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

from . import core as hmi
from . import runtime as run
from .config import HOST, PORT

WEB = Path(__file__).resolve().parent / "web"
PAGE = (WEB / "index.html").read_text(encoding="utf-8")
# 静态资源启动时读一次：和 PAGE 行为一致，改完重启生效，也不占每个请求的 IO。
ASSETS = {
    "/app.css": ((WEB / "app.css").read_bytes(), "text/css; charset=utf-8"),
    "/app.js": ((WEB / "app.js").read_bytes(), "application/javascript; charset=utf-8"),
}


class Handler(BaseHTTPRequestHandler):
    # 遥控指令每 50ms 一发，全是几十字节的小包。不关 Nagle 的话每次都要等
    # 延迟 ACK，实测往返固定多出 ~40ms，按住方向键就是一卡一卡的。
    disable_nagle_algorithm = True

    def _send(self, code, body, content_type):
        data = body if isinstance(body, bytes) else body.encode()
        self.send_response(code)
        self.send_header("Content-Type", content_type)
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def _json(self, payload, code=200):
        self._send(code, json.dumps(payload, ensure_ascii=False), "application/json; charset=utf-8")

    def do_GET(self):
        path = self.path.split("?", 1)[0]
        try:
            if path in ("/", "/index.html"):
                self._send(200, PAGE, "text/html; charset=utf-8")
                return
            if path in ASSETS:
                body, content_type = ASSETS[path]
                self._send(200, body, content_type)
                return
            if path == "/api/state":
                # 初始化还没跑完（GDK 那几秒）时**立刻**回 503，不要去抢主锁。
                # 以前这里直接 hmi.call()，而 _call() 第一句就是 _init()：
                # 请求会一直挂到初始化结束，网页就一直是"正在连接"。
                if not run.usable():
                    self._json({"error": "starting", "retry": True}, 503)
                    return
                try:
                    self._json(hmi.call(hmi.state_view))
                except Exception as exc:
                    if "Broken promise" in str(exc) or "future_error" in str(exc):
                        self._json({"error": "gdk_busy", "retry": True}, 503)
                        return
                    raise
                return
            if path == "/api/maps":
                if not run.usable():
                    self._json({"error": "starting", "retry": True}, 503)
                    return
                try:
                    self._json(hmi.call(hmi.map_list))
                except Exception as exc:
                    if "Broken promise" in str(exc) or "future_error" in str(exc):
                        self._json({"error": "gdk_busy", "retry": True}, 503)
                        return
                    raise
                return
            if path == "/api/logs":
                from urllib.parse import parse_qs, urlparse

                query = parse_qs(urlparse(self.path).query)
                limit = int((query.get("limit") or ["300"])[0])
                self._json(hmi.read_logs(limit))
                return
            if path == "/api/live.png":
                png = hmi.live_png()
                if not png:
                    self.send_response(204)
                    self.send_header("Content-Length", "0")
                    self.end_headers()
                    return
                self._send(200, png, "image/png")
                return
            if path == "/api/hd.png":
                self._send(200, hmi.call(hmi.hd_map_png), "image/png")
                return
            if path == "/api/hd_cloud.png":
                # 建图中没有底图，只有实时点云。没点就 204，前端会保留上一帧。
                blob = hmi.hd_cloud_png()
                if not blob:
                    self.send_response(204)
                    self.send_header("Content-Length", "0")
                    self.end_headers()
                    return
                self._send(200, blob, "image/png")
                return
            if path.startswith("/api/maps/") and path.endswith(".png"):
                map_id = int(path[len("/api/maps/") : -4])
                self._send(200, hmi.call(lambda: hmi.map_png(map_id)), "image/png")
                return
            if path.startswith("/api/maps/"):
                self._json(hmi.call(lambda: hmi.map_detail(int(path.rsplit("/", 1)[-1]))))
                return
            self._json({"error": "not found"}, 404)
        except Exception as exc:
            self._json({"error": str(exc)}, 500)

    def do_POST(self):
        path = self.path.split("?", 1)[0]
        try:
            length = int(self.headers.get("Content-Length", "0"))
            body = json.loads(self.rfile.read(length) or b"{}")
            op = body.get("op")
            if path == "/api/work":
                try:
                    self._json(hmi.call(lambda: hmi.work(op, body)))
                except Exception as exc:
                    if "Broken promise" in str(exc) or "future_error" in str(exc):
                        self._json({"error": "gdk_busy", "retry": True}, 503)
                        return
                    raise
                return
            if path != "/api/teleop":
                self._json({"error": "not found"}, 404)
                return
            try:
                # twist/stop 是每 50ms 一次的高频路径，走独立锁，别和状态轮询排队。
                if op in ("twist", "stop"):
                    self._json(hmi.call_teleop(lambda: hmi.teleop(op, body)))
                else:
                    self._json(hmi.call(lambda: hmi.teleop(op, body)))
            except Exception as exc:
                if "Broken promise" in str(exc) or "future_error" in str(exc):
                    self._json({"error": "gdk_busy", "retry": True}, 503)
                    return
                raise
        except Exception as exc:
            self._json({"error": str(exc)}, 500)

    def log_message(self, fmt, *args):
        print("%s - %s" % (self.address_string(), fmt % args), flush=True)


def build_server(host: str = "", port: int = 0) -> ThreadingHTTPServer:
    """网页服务器。端口 0 用 yaml 里的 PORT（默认 8877）。"""
    return ThreadingHTTPServer((host or HOST, int(port or PORT)), Handler)


def start_background(host: str = "", port: int = 0) -> ThreadingHTTPServer:
    server = build_server(host, port)
    thread = threading.Thread(target=server.serve_forever, name="agibot-web", daemon=True)
    thread.start()
    return server
