from __future__ import annotations

import json
from pathlib import Path
from typing import Any, Optional

from fastapi import FastAPI, Request
from fastapi.responses import FileResponse, JSONResponse
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel, Field

from arm_planner import __version__
from arm_planner.adapters.matplotlib_export import export_plan_pngs
from arm_planner.auth import (
    authenticate,
    create_session,
    destroy_session,
    get_session,
    load_auth_config,
)
from arm_planner.paths import config_dir, examples_dir
from arm_planner.service import PlanningService, ServiceError
from arm_planner.web.deps import get_service, set_service

PUBLIC_PREFIXES = (
    "/api/health",
    "/api/auth/",
    "/login",
    "/css/",
    "/js/",
    "/icons/",
    "/vendor/",
    "/models/",
)


class PlanRunBody(BaseModel):
    start: list[float]
    goal: list[float]
    params: Optional[dict[str, Any]] = None


class CompareBody(BaseModel):
    algorithms: list[str]
    start: list[float]
    goal: list[float]
    params: Optional[dict[str, Any]] = None


class PathBody(BaseModel):
    path: str


class SceneBody(BaseModel):
    frame: str = "world"
    collision_mode: str = "sphere_approx"
    obstacles: list[dict[str, Any]] = Field(default_factory=list)


class LoginBody(BaseModel):
    username: str
    password: str


class ExportBody(BaseModel):
    job_id: Optional[str] = None
    views: list[str] = Field(default_factory=lambda: ["workspace", "joints", "tree"])


class PreviewBody(BaseModel):
    q: list[float]


def _error_response(exc: ServiceError) -> JSONResponse:
    return JSONResponse(
        status_code=exc.http_status,
        content={
            "ok": False,
            "error": exc.code,
            "message": exc.message,
            "authRequired": exc.code == "auth_required",
            "loginPath": "/login",
            "detail": {},
        },
    )


def create_app(service: Optional[PlanningService] = None) -> FastAPI:
    if service is not None:
        set_service(service)
    app = FastAPI(title="arm-planner", version=__version__)
    static_dir = Path(__file__).resolve().parent / "static"

    @app.exception_handler(ServiceError)
    async def service_error_handler(_: Request, exc: ServiceError) -> JSONResponse:
        return _error_response(exc)

    @app.middleware("http")
    async def auth_gate(request: Request, call_next):
        cfg = load_auth_config()
        path = request.url.path
        if not cfg.enabled:
            return await call_next(request)
        if path == "/" or path.startswith(PUBLIC_PREFIXES) or path == "/favicon.ico":
            return await call_next(request)
        if path.startswith("/api/"):
            token = request.cookies.get(cfg.cookie_name)
            if not get_session(token, cfg):
                return JSONResponse(
                    status_code=401,
                    content={
                        "ok": False,
                        "error": "auth_required",
                        "message": "未登录",
                        "authRequired": True,
                        "loginPath": "/login",
                        "detail": {},
                    },
                )
        return await call_next(request)

    @app.get("/api/health")
    def health() -> dict[str, Any]:
        return get_service().health()

    @app.get("/api/auth/status")
    def auth_status() -> dict[str, Any]:
        cfg = load_auth_config()
        return {"auth_enabled": cfg.enabled}

    @app.get("/api/auth/me")
    def auth_me(request: Request) -> dict[str, Any]:
        cfg = load_auth_config()
        sess = get_session(request.cookies.get(cfg.cookie_name), cfg)
        if not cfg.enabled:
            return {"authenticated": True, "username": "local", "auth_disabled": True}
        if not sess:
            return {"authenticated": False}
        return {"authenticated": True, "username": sess.get("username")}

    @app.post("/api/auth/login")
    def auth_login(body: LoginBody) -> JSONResponse:
        cfg = load_auth_config()
        if not cfg.enabled:
            return JSONResponse({"ok": True, "auth_disabled": True})
        if not authenticate(body.username, body.password, cfg):
            return JSONResponse(
                status_code=401,
                content={"ok": False, "error": "auth_required", "message": "登录失败"},
            )
        token = create_session(body.username, cfg)
        resp = JSONResponse({"ok": True, "username": body.username})
        resp.set_cookie(cfg.cookie_name, token, httponly=True, samesite="lax", path="/")
        return resp

    @app.post("/api/auth/logout")
    def auth_logout(request: Request) -> JSONResponse:
        cfg = load_auth_config()
        destroy_session(request.cookies.get(cfg.cookie_name))
        resp = JSONResponse({"ok": True})
        resp.delete_cookie(cfg.cookie_name, path="/")
        return resp

    @app.get("/login")
    def login_page() -> FileResponse:
        return FileResponse(static_dir / "login.html")

    @app.get("/api/plan/algorithms")
    def algorithms() -> dict[str, Any]:
        return {"algorithms": get_service().algorithms()}

    @app.get("/api/plan/defaults")
    def plan_defaults() -> dict[str, Any]:
        return get_service().defaults.to_dict()

    @app.put("/api/plan/defaults")
    def put_plan_defaults(body: dict[str, Any]) -> dict[str, Any]:
        svc = get_service()
        svc.defaults = svc.defaults.merged(body)
        return svc.defaults.to_dict()

    @app.post("/api/plan/run")
    def plan_run(body: PlanRunBody) -> dict[str, Any]:
        result = get_service().run_plan(body.start, body.goal, body.params)
        return result.to_dict()

    @app.get("/api/plan/last")
    def plan_last() -> dict[str, Any]:
        last = get_service().last_result
        if last is None:
            raise ServiceError("not_found", "尚无规划结果", 404)
        return last.to_dict()

    @app.get("/api/plan/last/trajectory_fk")
    def plan_trajectory_fk() -> dict[str, Any]:
        return get_service().trajectory_fk()

    @app.post("/api/model/preview_fk")
    def model_preview_fk(body: PreviewBody) -> dict[str, Any]:
        return get_service().preview_fk(body.q)

    @app.get("/api/runtime/models-status")
    def models_status() -> dict[str, Any]:
        from arm_planner.paths_models import sensors_arm_models_dir

        root = sensors_arm_models_dir()
        return {
            "mounted": root is not None,
            "path": str(root) if root else None,
            "cs66_urdf": "/models/cs66/cs66.urdf" if root else None,
        }

    @app.get("/api/plan/compare/last")
    def compare_last() -> dict[str, Any]:
        last = get_service().last_compare
        if last is None:
            raise ServiceError("not_found", "尚无对比结果", 404)
        return last.to_dict()

    @app.post("/api/plan/cancel")
    def plan_cancel() -> dict[str, Any]:
        get_service().request_cancel()
        return {"ok": True}

    @app.post("/api/plan/compare")
    def plan_compare(body: CompareBody) -> dict[str, Any]:
        result = get_service().run_compare(body.algorithms, body.start, body.goal, body.params)
        return result.to_dict()

    @app.post("/api/plan/export/png")
    def export_png(body: ExportBody) -> dict[str, Any]:
        svc = get_service()
        result = svc.last_result
        if result is None:
            raise ServiceError("not_found", "尚无规划结果", 404)
        if body.job_id and body.job_id != result.job_id:
            raise ServiceError("not_found", "job_id 不匹配最近结果", 404)
        # ensure tree for tree view
        if "tree" in body.views and result.tree is None:
            # re-run not automatic; export sketch without tree edges
            pass
        files = export_plan_pngs(result, views=body.views)
        return {"ok": True, "files": files}

    @app.get("/api/model")
    def get_model() -> dict[str, Any]:
        robot = get_service().robot
        if robot is None:
            raise ServiceError("not_found", "未加载机械臂模型", 404)
        return robot.summary().to_dict()

    @app.post("/api/model/load")
    def model_load(body: PathBody) -> dict[str, Any]:
        return get_service().load_robot(body.path)

    @app.get("/api/scene")
    def get_scene() -> dict[str, Any]:
        return get_service().scene.to_dict()

    @app.put("/api/scene")
    def put_scene(body: SceneBody) -> dict[str, Any]:
        return get_service().set_scene(body.model_dump())

    @app.post("/api/scene/load")
    def scene_load(body: PathBody) -> dict[str, Any]:
        return get_service().load_scene(body.path)

    @app.post("/api/runtime/load-examples")
    def load_examples() -> dict[str, Any]:
        ex = examples_dir()
        return get_service().load_examples_bundle(
            ex / "robot_dh_6r.yaml",
            ex / "scene_table.yaml",
            ex / "plan_defaults.yaml",
        )

    @app.post("/api/runtime/load-cs66")
    def load_cs66() -> dict[str, Any]:
        """Load Elite CS66 MDH case imported from sensors-arm."""
        case = examples_dir() / "cs66"
        return get_service().load_examples_bundle(
            case / "robot_cs66.yaml",
            case / "scene_cs66.yaml",
            case / "plan_defaults.yaml",
        )

    @app.post("/api/runtime/apply-config")
    def apply_config(body: PathBody) -> dict[str, Any]:
        from arm_planner.runtime.reexec import schedule_reexec

        try:
            return schedule_reexec(body.path)
        except ValueError as exc:
            raise ServiceError("config_invalid", str(exc), 400) from exc

    @app.post("/api/shutdown")
    def shutdown() -> dict[str, Any]:
        from arm_planner.runtime.shutdown import request_shutdown

        return request_shutdown()

    from arm_planner.paths_models import sensors_arm_models_dir

    models_root = sensors_arm_models_dir()
    if models_root is not None:
        app.mount("/models", StaticFiles(directory=str(models_root)), name="models")

    if static_dir.is_dir():
        app.mount("/", StaticFiles(directory=str(static_dir), html=True), name="static")

    return app


def _load_host() -> dict[str, Any]:
    path = config_dir() / "host.json"
    if not path.exists():
        return {"auth_enabled": False}
    return json.loads(path.read_text(encoding="utf-8"))


def run_uvicorn(host: str = "127.0.0.1", port: int = 7050, load_examples: bool = True) -> None:
    import uvicorn

    svc = get_service()
    if load_examples:
        ex = examples_dir()
        try:
            svc.load_examples_bundle(
                ex / "robot_dh_6r.yaml",
                ex / "scene_table.yaml",
                ex / "plan_defaults.yaml",
            )
        except Exception:
            pass
    app = create_app(svc)
    uvicorn.run(app, host=host, port=port, log_level="info")
