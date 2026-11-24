from __future__ import annotations

import json
from pathlib import Path
from typing import Any, Optional

from fastapi import FastAPI, Request
from fastapi.responses import JSONResponse
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel, Field

from arm_planner import __version__
from arm_planner.paths import config_dir, examples_dir
from arm_planner.service import PlanningService, ServiceError
from arm_planner.web.deps import get_service, set_service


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


def _error_response(exc: ServiceError) -> JSONResponse:
    return JSONResponse(
        status_code=exc.http_status,
        content={
            "ok": False,
            "error": exc.code,
            "message": exc.message,
            "authRequired": False,
            "loginPath": "/login",
            "detail": {},
        },
    )


def create_app(service: Optional[PlanningService] = None) -> FastAPI:
    if service is not None:
        set_service(service)
    app = FastAPI(title="arm-planner", version=__version__)

    @app.exception_handler(ServiceError)
    async def service_error_handler(_: Request, exc: ServiceError) -> JSONResponse:
        return _error_response(exc)

    @app.get("/api/health")
    def health() -> dict[str, Any]:
        return get_service().health()

    @app.get("/api/auth/status")
    def auth_status() -> dict[str, Any]:
        host = _load_host()
        return {"auth_enabled": bool(host.get("auth_enabled", False))}

    @app.get("/api/auth/me")
    def auth_me() -> dict[str, Any]:
        return {"authenticated": True, "username": "local", "auth_disabled": True}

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

    @app.post("/api/plan/cancel")
    def plan_cancel() -> dict[str, Any]:
        get_service().request_cancel()
        return {"ok": True}

    @app.post("/api/plan/compare")
    def plan_compare(body: CompareBody) -> dict[str, Any]:
        result = get_service().run_compare(body.algorithms, body.start, body.goal, body.params)
        return result.to_dict()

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

    @app.post("/api/shutdown")
    def shutdown() -> dict[str, Any]:
        # Full async force-exit wired in P3; P1 acknowledges cleanly.
        return {"ok": True, "message": "shutdown requested (noop until desktop shell)"}

    static_dir = Path(__file__).resolve().parent / "static"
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