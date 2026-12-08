"""能力层 HTTP 皮（:8001）。路由只转发，逻辑在 service.py。

缺字段 / 忙 / 未就绪多数仍是 HTTP 200，body 里 accepted=false + error_code。
未知路径才 404。调用方用 POST /goto 和 GET /status/{request_id}。
"""

from __future__ import annotations

import logging
from pathlib import Path
from typing import Any, Dict, Optional

from fastapi import Body, FastAPI, File, Form, Request, UploadFile
from fastapi.exceptions import RequestValidationError
from fastapi.responses import JSONResponse, Response
from starlette.exceptions import HTTPException as StarletteHTTPException

from navigation.service import NavigationService

LOGGER = logging.getLogger(__name__)

# 立体点云页面和它的静态资源（three.js 已随包带上，现场没外网也能开）。
WEB_DIR = Path(__file__).resolve().parent / "agibot_runtime" / "web"
WEB_MIME = {
    ".html": "text/html; charset=utf-8",
    ".js": "application/javascript; charset=utf-8",
    ".css": "text/css; charset=utf-8",
    ".png": "image/png",
    ".svg": "image/svg+xml",
}


def _web_file(name: str) -> Response:
    """取 web 目录下的文件。路径必须落在 WEB_DIR 里（挡住 ../ 穿越）。"""
    target = (WEB_DIR / name).resolve()
    if WEB_DIR not in target.parents and target != WEB_DIR:
        raise StarletteHTTPException(status_code=404)
    if not target.is_file():
        raise StarletteHTTPException(status_code=404)
    # glb 有 6MB，每次刷页面重下一遍太浪费：静态的模型允许浏览器缓存，
    # 换模型时改文件名或硬刷。页面本身和 js 仍然 no-store，免得改完不生效。
    cache = "public, max-age=86400" if target.suffix == ".glb" else "no-store"
    return Response(
        content=target.read_bytes(),
        media_type=WEB_MIME.get(target.suffix, "application/octet-stream"),
        headers={"Cache-Control": cache},
    )


def _viz_module():
    """智元才有的 viz 模块；别的底盘上 import 不到，返回 None。"""
    try:
        from navigation.agibot_runtime import viz
    except Exception:
        return None
    return viz


def _viz_enabled() -> bool:
    viz = _viz_module()
    return bool(viz and viz.enabled())


def _pointcloud_blob(src: str):
    viz = _viz_module()
    if viz is None or not viz.enabled():
        return b"", {"ok": False, "error": "viz disabled"}
    return viz.snapshot(src if src in viz.SOURCES else "front")


def create_app(service: NavigationService) -> FastAPI:
    app = FastAPI(
        title="Navigation",
        version="0.1",
        docs_url="/docs",
        redoc_url=None,
    )
    _install_contract_errors(app, domain="NAVIGATION")

    @app.middleware("http")
    async def log_requests(request: Request, call_next):
        write_policy = getattr(service.adapter, 'allows_http_write', None)
        if request.method not in {'GET', 'HEAD', 'OPTIONS'} and callable(write_policy):
            if write_policy(request.url.path) is not True:
                return JSONResponse({'accepted': False, 'terminal_state': 'REJECTED',
                    'error_code': 'NAVIGATION_UNAVAILABLE',
                    'message': 'owned-action profile does not authorize this write'}, status_code=403)
        response = await call_next(request)
        LOGGER.info(
            "HTTP %s %s from %s -> %s",
            request.method,
            request.url.path,
            request.client.host if request.client else "-",
            response.status_code,
        )
        return response

    @app.get("/health")
    def health() -> Dict[str, Any]:
        # {"ok": true} 才算就绪。未定位为 false。
        return service.health()

    @app.get("/state")
    def state() -> Dict[str, Any]:
        return service.state()

    @app.get("/status")
    def status() -> Dict[str, Any]:
        return service.current_status()

    @app.get("/status/{request_id}")
    def status_of(request_id: str) -> Dict[str, Any]:
        # 轮询这个看终态：SUCCEEDED / FAILED / ...
        return service.status_of(request_id)

    @app.get("/state/{request_id}")
    def state_of(request_id: str) -> Dict[str, Any]:
        # 智元工作台是问 /state/{request_id}，不是 /status/{request_id}。以前没这条
        # 路由，它每次轮询都吃 404，页面就一直"待确认 / 没有这次操作"，永远等不到
        # 终态。和 /status/{id} 同一个来源，只是换个名字。
        return service.status_of(request_id)

    @app.get("/shelves")
    def shelves(request: Request, map_id: str = "") -> Dict[str, Any]:
        if set(request.query_params) != {"map_id"} or len(request.query_params.getlist("map_id")) != 1:
            return {"accepted": False, "terminal_state": "REJECTED", "error_code": "NAVIGATION_INVALID_REQUEST", "message": "Exactly one map_id query parameter is required"}
        return service.shelves.get(map_id)

    @app.put("/shelves")
    def put_shelves(body: Dict[str, Any] = Body(default_factory=dict)) -> Dict[str, Any]:
        return service.shelves.put(body)

    @app.post("/stations/resolve")
    def resolve_station(body: Dict[str, Any] = Body(default_factory=dict)) -> Dict[str, Any]:
        return service.shelves.resolve(body)

    @app.get("/map")
    def map_info() -> Dict[str, Any]:
        return service.map_info()

    @app.get("/map/grid")
    def map_grid(map_id: str = "") -> Dict[str, Any]:
        # 底图生成用。格子是 8877 取图的原值，另带宽高、分辨率、原点。不传 map_id 就是当前图。
        body = service.map_grid(map_id)
        if body is None:
            raise StarletteHTTPException(status_code=404)
        return body

    @app.get("/maps")
    def maps_catalog() -> Dict[str, Any]:
        # 目录。current_map_id 是快照编号，不是底盘图名。
        return service.maps_catalog()

    # 智元工作台按 /navigation/* 取数（左侧地图目录、右侧导航状态）。
    # 只做别名，数据仍由 /maps、/state 生成，避免两套口径。
    @app.get("/navigation/maps")
    def navigation_maps() -> Dict[str, Any]:
        return {"ok": True, **service.maps_catalog()}

    @app.get("/navigation/maps/{map_id}")
    def navigation_map_detail(map_id: str) -> Dict[str, Any]:
        # 工作台按 REST 拼了 /navigation/maps/{id} 取单张图。以前没这条路由，
        # 日志里 13:25~13:55 它一直在 404 重试（取图慢有一半是这个）。
        body = service.map_detail(map_id)
        if body is None:
            raise StarletteHTTPException(status_code=404)
        return {"ok": True, **body}

    @app.get("/navigation/view")
    def navigation_view() -> Dict[str, Any]:
        body = {"ok": True, **service.state()}
        # 工作台要的读数（定位、限速、避障、点云、实时栅格元数据）。
        # 和 8877 的 /api/state 同一份来源，取不到就不带这块，不挡住原来的字段。
        extras = getattr(service, "view_extras", None)
        body["navigation"] = extras() if callable(extras) else {}
        return body

    @app.get("/navigation/state")
    def navigation_state() -> Dict[str, Any]:
        # 工作台轮询 /navigation/state 取导航状态。以前没这条路由，日志里它一直
        # 404（控制台刷"收到 404"就是这里）。和 /navigation/view 同一份数据。
        return navigation_view()

    @app.post("/navigation/work")
    def navigation_work(body: Dict[str, Any] = Body(default_factory=dict)) -> Dict[str, Any]:
        # 工作台的点位增改制、切图、扫描、重定位、建图、二次微调。
        return service.work(body)

    @app.post("/navigation/teleop")
    def navigation_teleop(body: Dict[str, Any] = Body(default_factory=dict)) -> Dict[str, Any]:
        # enable / twist / stop / disable。松手发 stop，退出发 disable。
        return service.teleop(body)

    @app.post("/navigation/mode")
    def navigation_mode(body: Dict[str, Any] = Body(default_factory=dict)) -> Dict[str, Any]:
        # {"mode": "precision" | "normal"}。实际模式从 /navigation/view 读回。
        return service.mode(body)

    @app.get("/navigation/live/image")
    def navigation_live_image() -> Response:
        # 普通建图的实时栅格。暂无帧回 204，前端保留上一帧。
        blob = service.live_image()
        if not blob:
            return Response(status_code=204)
        return Response(content=blob, media_type="image/png")

    @app.get("/visual", include_in_schema=False)
    def visual_page() -> Response:
        # 立体点云：前雷达原始 3D 点 + 贴地 freespace 点 + 车体，浏览器里拖着看。
        if not _viz_enabled():
            return Response(
                content="立体点云已在 config/navigation.json 的 agibot.viz.enabled 里关闭",
                status_code=404, media_type="text/plain; charset=utf-8",
            )
        return _web_file("visual.html")

    @app.get("/visual/{asset:path}", include_in_schema=False)
    def visual_asset(asset: str) -> Response:
        return _web_file(asset)

    @app.get("/navigation/pointcloud")
    def navigation_pointcloud(src: str = "front") -> Response:
        # 二进制：8 字节头（点数, 数据年龄 ms）+ float32 xyz（base_link 系）。
        # 用二进制是因为 1 万个点走 JSON 要 400KB/帧，10Hz 撑不住。
        # 这个口自己会记"有人在看"，没人看时车上不再解析点云。
        # src=front|back：前后雷达分开拉，页面各自开关、各自报数据年龄。
        blob, _meta = _pointcloud_blob(src)
        if not blob:
            return Response(status_code=204)
        return Response(content=blob, media_type="application/octet-stream")

    @app.get("/navigation/costmap3d")
    def navigation_costmap3d() -> Response:
        # 3D 代价图：栅格顶点高度 + 代价，客户端直接当网格画。
        # 只在页面勾上"3D 代价图"时才会被请求 —— 没人勾就不算，见 viz.costmap3d。
        try:
            from navigation.agibot_runtime import viz
        except Exception:
            return Response(status_code=204)
        if not viz.enabled():
            return Response(status_code=204)
        blob, meta = viz.costmap3d()
        if not blob:
            return Response(status_code=204)
        # 高度带放进响应头：页面上要能看见当前阈值，不然调了配置不知道生效没
        return Response(
            content=blob,
            media_type="application/octet-stream",
            headers={
                "X-Cost-Zmin": "%.2f" % meta.get("z_min", 0.0),
                "X-Cost-Zmax": "%.2f" % meta.get("z_max", 0.0),
                "X-Cost-Inflate": "%.2f" % meta.get("inflate", 0.0),
            },
        )

    @app.get("/navigation/costmap3d/options")
    def navigation_costmap3d_options() -> Dict[str, Any]:
        # 页面滑块用：读当前高度带/山包半径，不触发代价图计算。
        try:
            from navigation.agibot_runtime import viz
        except Exception:
            return {"ok": False, "error": "viz unavailable"}
        return {"ok": True, "options": viz.options()}

    @app.post("/navigation/costmap3d/options")
    def navigation_costmap3d_set_options(
        body: Optional[Dict[str, Any]] = Body(default=None),
    ) -> Dict[str, Any]:
        # 只改进程内存里的参数，不写 config/navigation.json —— 重启回配置文件的值。
        # 返回改完的生效值（z_min/z_max 反了会被换回来），页面拿它回填滑块。
        try:
            from navigation.agibot_runtime import viz
        except Exception:
            return {"ok": False, "error": "viz unavailable"}
        if not viz.enabled():
            return {"ok": False, "error": "viz disabled"}
        return {"ok": True, "options": viz.set_options(**(body or {}))}

    @app.get("/navigation/logs")
    def navigation_logs(limit: int = 300) -> Dict[str, Any]:
        # 页面"刷新日志"用。只看去点的筛选由工作台做。
        return service.logs(limit)

    @app.get("/maps/files/{file_id}")
    def export_file(file_id: str) -> Response:
        # 下载导出留下的 zip。没有这份编号就 404。
        payload = service.export_file(file_id)
        if payload is None:
            raise StarletteHTTPException(status_code=404)
        return Response(content=payload, media_type="application/zip")

    @app.delete("/maps/{map_id}")
    def delete_map(map_id: str, body: Dict[str, Any] = Body(default_factory=dict)) -> Dict[str, Any]:
        # 当前图不能删。其他图按底盘目录的图名删。
        return service.delete_map(map_id, body)

    @app.get("/maps/{map_id}")
    def map_detail(map_id: str) -> Dict[str, Any]:
        body = service.map_detail(map_id)
        if body is None:
            raise StarletteHTTPException(status_code=404)
        return body

    @app.post("/refresh_stations")
    def refresh_stations() -> Dict[str, Any]:
        # 启动已拉过一次。这个口给现场手动再刷；不切 MATRIX 原图。
        return service.refresh_stations()

    @app.post("/goto")
    def goto(body: Dict[str, Any] = Body(default_factory=dict)) -> Dict[str, Any]:
        # 先回 ACCEPTED，车在后台线程里走；不要以为 200 就是到站了。
        return service.goto(body)

    @app.post("/gotoauto")
    def goto_auto(body: Dict[str, Any] = Body(default_factory=dict)) -> Dict[str, Any]:
        # 自由导航。请求体和 /goto 一样，不走路径。
        return service.goto_auto(body)

    @app.post("/stop")
    def stop(body: Optional[Dict[str, Any]] = Body(default_factory=dict)) -> Dict[str, Any]:
        return service.stop(body or {})

    @app.post("/tune")
    def tune(body: Dict[str, Any] = Body(default_factory=dict)) -> Dict[str, Any]:
        # 速度 / 3D 避障 / 膨胀。立刻回 operation_id；重启进度用 GET /tune/{operation_id}。
        return service.tune(body)

    @app.get("/tune/{operation_id}")
    def tune_status(operation_id: str) -> Dict[str, Any]:
        body = service.tune_status(operation_id)
        if body is None:
            raise StarletteHTTPException(status_code=404)
        return body

    @app.post("/speed_level")
    def speed_level(body: Dict[str, Any] = Body(default_factory=dict)) -> Dict[str, Any]:
        # 全局导航速度级别 1～100；单次去站点 / 批量测试都会用这个档位。
        return service.set_speed_level(body)

    @app.get("/angular_speed")
    def get_angular_speed() -> Dict[str, Any]:
        return service.get_angular_speed()

    @app.post("/angular_speed")
    def set_angular_speed(body: Dict[str, Any] = Body(default_factory=dict)) -> Dict[str, Any]:
        # 全局转向角速度 °/s；影响自动导航原地转向 / 到站朝向调整。
        return service.set_angular_speed(body)

    @app.post("/cancel")
    def cancel(body: Dict[str, Any] = Body(default_factory=dict)) -> Dict[str, Any]:
        return service.cancel(body)

    @app.post("/load_map")
    def load_map(body: Dict[str, Any] = Body(default_factory=dict)) -> Dict[str, Any]:
        # 加载当前图：回站点 + occupancy，不切 MATRIX。
        return service.load_map(body)

    @app.post("/maps/drawing/start")
    def drawing_start(body: Dict[str, Any] = Body(default_factory=dict)) -> Dict[str, Any]:
        # 开始扫图。底盘进入绘制后才回 collecting。
        return service.drawing_start(body)

    @app.get("/maps/drawing/{session_id}")
    def drawing_preview(session_id: str) -> Dict[str, Any]:
        # 看这一次扫图。栅格还没有时 preview 是 null。
        body = service.drawing_preview(session_id)
        if body is None:
            raise StarletteHTTPException(status_code=404)
        return body

    @app.post("/maps/drawing/finish")
    def drawing_finish(body: Dict[str, Any] = Body(default_factory=dict)) -> Dict[str, Any]:
        # 保存扫图。定位恢复才把这张图收成当前图。
        return service.drawing_finish(body)

    @app.post("/maps/drawing/cancel")
    def drawing_cancel(body: Dict[str, Any] = Body(default_factory=dict)) -> Dict[str, Any]:
        # 放弃扫图，不保存。
        return service.drawing_cancel(body)

    @app.post("/maps/switch")
    def switch_map(body: Dict[str, Any] = Body(default_factory=dict)) -> Dict[str, Any]:
        # 切到目标图。定位恢复才换成当前图，定不上就切回。
        return service.switch_map(body)

    @app.post("/relocalize")
    def relocalize(body: Dict[str, Any] = Body(default_factory=dict)) -> Dict[str, Any]:
        # 掉定位后强制定位，不换图。现场运维用，不进比赛接口面。
        return service.relocalize(body)

    @app.post("/maps/upload")
    async def upload_map(
        request_id: str = Form(default=""),
        map_name: str = Form(default=""),
        file: UploadFile = File(default=None),
    ) -> Dict[str, Any]:
        # 恢复完整包。沿用包内编号，不切当前图。
        payload = await file.read() if file is not None else b""
        return service.upload_map(
            {"request_id": request_id, "map_name": map_name, "file": payload}
        )

    @app.post("/maps/export")
    def export_map(body: Dict[str, Any] = Body(default_factory=dict)) -> Dict[str, Any]:
        # 导出指定快照的完整包。字节用 GET /maps/files/{file_id} 取。
        return service.export_map(body)

    @app.post("/maps/save")
    def save_map(body: Dict[str, Any] = Body(default_factory=dict)) -> Dict[str, Any]:
        # 改当前图已有站点的坐标。栅格用底盘原来的图，不切图。
        return service.save_map(body)

    @app.post("/maps/import")
    def import_map(body: Dict[str, Any] = Body(default_factory=dict)) -> Dict[str, Any]:
        # 把 json 打成 FMS 包写进底盘目录。不切换当前正在用的图。
        return service.import_map(body)

    @app.post("/maps/manual")
    def manual_move(body: Dict[str, Any] = Body(default_factory=dict)) -> Dict[str, Any]:
        # 平台 command：forward/backward/left/right。sn 是云端设备号，底盘不用。
        return service.manual_move(body)

    @app.post("/maps/emergency")
    def emergency(body: Dict[str, Any] = Body(default_factory=dict)) -> Dict[str, Any]:
        # engaged true 触发底盘急停，false 解除。sn 可带，nav 不看。
        return service.emergency(body)

    return app


def _install_contract_errors(app: FastAPI, *, domain: str) -> None:
    @app.exception_handler(StarletteHTTPException)
    async def http_error(_request: Request, exc: StarletteHTTPException) -> JSONResponse:
        if exc.status_code == 404:
            LOGGER.warning("HTTP %s %s -> 404", _request.method, _request.url.path)
            return JSONResponse(
                status_code=404,
                content={"ok": False, "error_code": "NOT_FOUND"},
            )
        return JSONResponse(
            status_code=exc.status_code,
            content={"ok": False, "error_code": f"{domain}_HTTP", "message": str(exc.detail)},
        )

    @app.exception_handler(RequestValidationError)
    async def invalid_payload(_request: Request, exc: RequestValidationError) -> JSONResponse:
        LOGGER.warning("invalid JSON: %s", exc.errors())
        return JSONResponse(
            status_code=400,
            content={"ok": False, "error_code": "INVALID_JSON", "message": "invalid JSON"},
        )
