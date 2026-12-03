from __future__ import annotations

import json
import time
from pathlib import Path
from typing import Any, Optional

from fastapi import FastAPI, Request
from fastapi.openapi.utils import get_openapi
from fastapi.responses import FileResponse, JSONResponse, StreamingResponse
from fastapi.staticfiles import StaticFiles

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
from arm_planner.web.api_models import (
    AdapterPreviewBody,
    ApiCatalogOut,
    CalibrateFkBody,
    CaseDirBody,
    CompareBody,
    CompareSelectBody,
    CreateRobotProfileBody,
    ExecutionAnalyzeBody,
    ExecutionExecutabilityBody,
    ExecutionExportBody,
    ExecutionPlayBody,
    ExecutionSessionCompleteBody,
    ExecutionSessionOpenBody,
    ExecutionStopBody,
    ExecutionTelemetryBody,
    ExportBody,
    ExportJsonBody,
    LoginBody,
    PathBody,
    PathOptimizeBody,
    OptimizeCompareBody,
    TrajOptimizeBody,
    ToppRetimeBody,
    PlanParamsBody,
    PlanRunBody,
    PoseBody,
    PathFkBody,
    JointConvertBody,
    PreviewBody,
    ProfileAdapterBody,
    ProfileBody,
    R8Body,
    R8ParamsBody,
    R8RecipeRunBody,
    GplusAnalyzeBody,
    GplusBatchBody,
    GplusRunBody,
    SceneBody,
    SceneCatalogApplyBody,
    ScenePosePairBody,
    SceneWriteOut,
    TimedTrajectoryOut,
    ToolBody,
    TrajectoryExecutabilityBody,
    TrajectoryGenerateBody,
    TrajectoryParamsBody,
    TrajectoryVerifyBody,
    VideoRecordBody,
    VizCalibBody,
    WorkspaceVizOut,
    DynamicsRecordSamplesBody,
    DynamicsIdentifyBody,
    DynamicsExcitationBody,
    DynamicsParamsPutBody,
)
from arm_planner.web.deps import get_service, set_service

PUBLIC_EXACT = {
    "/api",
    "/api/health",
    "/docs",
    "/redoc",
    "/openapi.json",
    "/login",
    "/favicon.ico",
}
PUBLIC_PREFIXES = (
    "/api/auth/",
    "/css/",
    "/js/",
    "/icons/",
    "/vendor/",
    "/models/",
)

OPENAPI_TAGS = [
    {"name": "system", "description": "健康检查与服务目录"},
    {"name": "auth", "description": "登录会话（可关闭）"},
    {
        "name": "model",
        "description": "机械臂模型、工具、FK/IK、R6 标定（FK 核对 / viz / 惯性审计）",
    },
    {"name": "scene", "description": "场景与障碍物（支持用户覆盖持久化）"},
    {"name": "plan", "description": "路径规划、多算法对比/切换、取消、导出、画布 FK"},
    {
        "name": "trajectory",
        "description": "路径→带时间可执行轨迹（梯形 / S 曲线；coast/stop）；沿关节折线定时，不改几何",
    },
    {
        "name": "execution",
        "description": (
            "执行适配器与跟踪：翻译/导出契约；拉模式 analyze；"
            "推模式 session+telemetry；Mock play 仅演示（不连臂）"
        ),
    },
    {"name": "runtime", "description": "构型加载与运行时控制"},
    {
        "name": "r8",
        "description": (
            "R8 MoveIt/OMPL（Linux Foxy）：专用 REST（sync/plan/compare/pull-path/launch/stop）"
            "与 recipes 组合；兼容 preview/run；"
            "关节 machine↔URDF 见 POST /api/model/joint_convert；"
            "不替代本仓规划，旁路 ROS 工作空间 ec616_moveit_ws"
        ),
    },
    {
        "name": "gplus",
        "description": (
            "G+ 工业差距补齐（G1–G12）：离线准备、门禁/证据/catalog 跑分、"
            "真机 playbook；见 docs/与工业主力规划器的差距.md"
        ),
    },
]

API_DESCRIPTION = (
    "机械臂路径规划服务：同一进程同时提供 **GUI**（`/`）与 **HTTP API**（`/api/*`）。\n\n"
    "- Swagger UI：[`/docs`](/docs)\n"
    "- ReDoc：[`/redoc`](/redoc)\n"
    "- OpenAPI JSON：[`/openapi.json`](/openapi.json)\n"
    "- 服务目录：[`GET /api`](/api)\n\n"
    "## 典型调用链\n\n"
    "1. （可选）`POST /api/runtime/profiles` 创建机械臂构型；或 `POST /api/runtime/load-profile`（`demo_6r` | `elite_cs66` | `elite_ec616` | 用户 id）\n"
    "2. （可选）`PUT /api/model/tool`、`PUT /api/scene`（场景默认持久化到用户目录）\n"
    "3. `POST /api/plan/run` → 成功时**自动**生成时间轨迹\n"
    "4. `GET /api/plan/last` / `GET /api/plan/last/trajectory`\n"
    "5. 画布：`GET /api/plan/last/workspace_viz` "
    "（或分别取 `trajectory_fk` / `timed_trajectory_fk`）\n"
    "6. （可选）多机位录像：`POST /api/plan/last/video` "
    "（参数 source/speed/cameras/layout…，响应为 MP4 文件下载）\n"
    "7. （可选）`POST /api/plan/trajectory` 用新参数重生成；"
    "`POST /api/plan/compare` + `POST /api/plan/compare/select` 切换结果\n"
    "9. （可选）`POST /api/execution/preview` 或 `export`：命令契约\n"
    "10. 跟踪（本服务不连臂；客户端读 30004 / 写 reverse）：\n"
    "   - **拉（2）**：`POST /api/execution/export` → "
    "`POST /api/execution/sessions/analyze`\n"
    "   - **推（4）**：`POST /api/execution/sessions` → "
    "`.../{id}/telemetry` → `GET .../{id}` → `.../{id}/complete`\n\n"
    "## 说明\n\n"
    "- 规划碰撞分辨率由 `collision_resolution` 控制；轨迹只在已规划关节折线上定时。\n"
    "- `PUT /api/scene?persist=false` 可跳过写盘。\n"
    "- 真机控臂在客户端；本服务只导出名义并分析实测。Mock play 仅 UI 演示。\n"
)


def _error_response(exc: ServiceError) -> JSONResponse:
    return JSONResponse(
        status_code=exc.http_status,
        content={
            "ok": False,
            "error": exc.code,
            "message": exc.message,
            "authRequired": exc.code == "auth_required",
            "loginPath": "/login",
            "detail": dict(getattr(exc, "detail", None) or {}),
        },
    )


def _params_dict(body: Optional[PlanParamsBody]) -> Optional[dict[str, Any]]:
    if body is None:
        return None
    return body.model_dump(exclude_none=True)


def create_app(service: Optional[PlanningService] = None) -> FastAPI:
    if service is not None:
        set_service(service)

    app = FastAPI(
        title="arm-planner API",
        version=__version__,
        description=API_DESCRIPTION,
        docs_url="/docs",
        redoc_url="/redoc",
        openapi_url="/openapi.json",
        openapi_tags=OPENAPI_TAGS,
    )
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
        if path == "/" or path in PUBLIC_EXACT or path.startswith(PUBLIC_PREFIXES):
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

    # ---- system ----
    @app.get(
        "/api",
        tags=["system"],
        summary="API 服务目录",
        response_model=ApiCatalogOut,
    )
    def api_index() -> dict[str, Any]:
        return {
            "ok": True,
            "name": "arm-planner",
            "version": __version__,
            "gui": "/",
            "docs": "/docs",
            "redoc": "/redoc",
            "openapi": "/openapi.json",
            "groups": {
                "system": ["/api", "/api/health"],
                "auth": [
                    "/api/auth/status",
                    "/api/auth/me",
                    "/api/auth/login",
                    "/api/auth/logout",
                ],
                "model": [
                    "/api/model",
                    "/api/model/load",
                    "/api/model/fk",
                    "/api/model/ik",
                    "/api/model/preview_fk",
                    "/api/model/path_fk",
                    "/api/model/joint_convert",
                    "/api/model/tool",
                ],
                "scene": [
                    "GET|PUT /api/scene",
                    "POST /api/scene/load",
                    "POST /api/scene/reset",
                    "GET /api/scene/catalog",
                    "POST /api/scene/catalog/apply",
                    "POST /api/scene/pose-pair",
                ],
                "plan": [
                    "/api/plan/algorithms",
                    "/api/plan/defaults",
                    "/api/plan/run",
                    "/api/plan/last",
                    "/api/plan/last/trajectory_fk",
                    "/api/plan/last/workspace_viz",
                    "/api/plan/cancel",
                    "/api/plan/compare",
                    "/api/plan/compare/last",
                    "/api/plan/compare/select",
                    "/api/plan/export/png",
                    "/api/plan/export/json",
                    "GET /api/plan/video/cameras",
                    "POST /api/plan/last/video",
                    "POST /api/plan/last/video/meta",
                ],
                "trajectory": [
                    "GET|PUT /api/plan/trajectory/defaults",
                    "POST /api/plan/trajectory",
                    "POST /api/plan/path-optimize",
                    "GET /api/plan/last/path-optimize",
                    "POST /api/plan/traj-optimize",
                    "GET /api/plan/last/traj-optimize",
                    "POST /api/plan/optimize-compare",
                    "GET /api/plan/last/optimize-compare",
                    "GET /api/plan/last/trajectory",
                    "GET|POST /api/plan/last/trajectory/verify",
                    "GET|POST /api/plan/last/trajectory/executability",
                    "GET /api/plan/last/timed_trajectory_fk",
                ],
                "execution": [
                    "GET /api/execution/adapters",
                    "POST /api/execution/preview",
                    "POST /api/execution/export",
                    "POST /api/execution/executability",
                    "POST /api/execution/sessions/analyze",
                    "POST /api/execution/sessions",
                    "POST /api/execution/sessions/{id}/telemetry",
                    "GET /api/execution/sessions/{id}",
                    "POST /api/execution/sessions/{id}/complete",
                    "POST /api/execution/play",
                    "POST /api/execution/stop",
                    "GET /api/execution/status",
                    "GET /api/execution/stream",
                ],
                "runtime": [
                    "GET|POST /api/runtime/profiles",
                    "PUT|GET /api/runtime/profiles/{id}/adapter",
                    "GET /api/runtime/adapter",
                    "DELETE /api/runtime/profiles/{id}",
                    "/api/runtime/load-profile",
                    "/api/runtime/load-case",
                    "/api/runtime/load-examples",
                    "/api/runtime/load-cs66",
                    "/api/runtime/load-ec616",
                    "/api/runtime/models-status",
                    "GET|PUT /api/runtime/planner-backend",
                    "/api/runtime/apply-config",
                    "/api/shutdown",
                ],
                "r8": [
                    "GET /api/r8/actions",
                    "GET /api/r8/status",
                    "GET /api/r8/recipes",
                    "POST /api/r8/preview",
                    "POST /api/r8/run",
                    "POST /api/r8/sync",
                    "POST /api/r8/plan",
                    "POST /api/r8/compare",
                    "POST /api/r8/pull-path",
                    "POST /api/r8/launch",
                    "POST /api/r8/stop",
                    "POST /api/r8/recipes/{recipe_id}/run",
                ],
            },
            "typical_flow": [
                "POST /api/runtime/profiles（可选：创建机械臂构型）",
                "POST /api/runtime/load-profile",
                "PUT /api/model/tool（可选）",
                "PUT /api/scene（可选）",
                "POST /api/plan/run",
                "GET /api/plan/last/trajectory",
                "GET /api/plan/last/workspace_viz",
                "POST /api/model/joint_convert（R8 同步关节空间）",
                "GET /api/r8/status → POST /api/r8/sync → POST /api/r8/plan → POST /api/r8/pull-path",
                "或 POST /api/r8/recipes/headless_plan/run",
                "POST /api/plan/last/video（多机位 MP4 下载）",
            ],
        }

    @app.get("/api/health", tags=["system"], summary="健康检查")
    def health() -> dict[str, Any]:
        return get_service().health()

    # ---- auth ----
    @app.get("/api/auth/status", tags=["auth"])
    def auth_status() -> dict[str, Any]:
        cfg = load_auth_config()
        return {"auth_enabled": cfg.enabled}

    @app.get("/api/auth/me", tags=["auth"])
    def auth_me(request: Request) -> dict[str, Any]:
        cfg = load_auth_config()
        sess = get_session(request.cookies.get(cfg.cookie_name), cfg)
        if not cfg.enabled:
            return {"authenticated": True, "username": "local", "auth_disabled": True}
        if not sess:
            return {"authenticated": False}
        return {"authenticated": True, "username": sess.get("username")}

    @app.post("/api/auth/login", tags=["auth"])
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

    @app.post("/api/auth/logout", tags=["auth"])
    def auth_logout(request: Request) -> JSONResponse:
        cfg = load_auth_config()
        destroy_session(request.cookies.get(cfg.cookie_name))
        resp = JSONResponse({"ok": True})
        resp.delete_cookie(cfg.cookie_name, path="/")
        return resp

    # ---- plan ----
    @app.get("/api/plan/algorithms", tags=["plan"], summary="可用规划算法")
    def algorithms() -> dict[str, Any]:
        return {"algorithms": get_service().algorithms()}

    @app.get("/api/plan/defaults", tags=["plan"], summary="当前规划默认参数")
    def plan_defaults() -> dict[str, Any]:
        return get_service().defaults.to_dict()

    @app.put("/api/plan/defaults", tags=["plan"], summary="更新规划默认参数")
    def put_plan_defaults(body: PlanParamsBody) -> dict[str, Any]:
        svc = get_service()
        svc.defaults = svc.defaults.merged(_params_dict(body))
        return svc.defaults.to_dict()

    @app.post(
        "/api/plan/run",
        tags=["plan"],
        summary="运行路径规划",
        description=(
            "成功时自动生成 TimedTrajectory 并强制碰撞复核通过才发布路径/轨迹；"
            "复核失败则换种子重规划（默认最多 5 次，见 extra.collision_replan_attempts）。"
            "全部失败时 success=false 且 path 为空（不展示碰撞路径）。"
        ),
    )
    def plan_run(body: PlanRunBody) -> dict[str, Any]:
        result = get_service().run_plan(
            body.start,
            body.goal,
            _params_dict(body.params),
            store=bool(body.store),
        )
        return result.to_dict()

    @app.get("/api/plan/last", tags=["plan"], summary="最近一次规划结果")
    def plan_last() -> dict[str, Any]:
        last = get_service().last_result
        if last is None:
            raise ServiceError("not_found", "尚无规划结果", 404)
        return last.to_dict()

    @app.get("/api/plan/last/trajectory_fk", tags=["plan"], summary="最近路径的 FK 帧（几何路点）")
    def plan_trajectory_fk() -> dict[str, Any]:
        return get_service().trajectory_fk()

    @app.get(
        "/api/plan/last/timed_trajectory_fk",
        tags=["trajectory"],
        summary="最近时间轨迹的 FK 帧（真实运动采样）",
        description="对 TimedTrajectory.samples 做 FK，供三维真实运动预览。",
    )
    def plan_timed_trajectory_fk() -> dict[str, Any]:
        return get_service().timed_trajectory_fk()

    @app.get(
        "/api/plan/last/workspace_viz",
        tags=["plan"],
        summary="画布预览：路径路点 + 时间轨迹 FK",
        response_model=WorkspaceVizOut,
        description="合并几何路径 FK 与时间轨迹 FK，供 GUI Three.js 一次拉取。",
    )
    def plan_workspace_viz() -> dict[str, Any]:
        return get_service().workspace_viz()

    @app.get(
        "/api/plan/trajectory/defaults",
        tags=["trajectory"],
        summary="轨迹生成默认参数",
        response_model=TrajectoryParamsBody,
    )
    def trajectory_defaults() -> dict[str, Any]:
        return get_service().get_trajectory_defaults()

    @app.put(
        "/api/plan/trajectory/defaults",
        tags=["trajectory"],
        summary="更新轨迹生成默认参数",
        response_model=TrajectoryParamsBody,
    )
    def put_trajectory_defaults(body: TrajectoryParamsBody) -> dict[str, Any]:
        return get_service().set_trajectory_defaults(
            body.model_dump(exclude_none=True)
        )

    @app.post(
        "/api/plan/trajectory",
        tags=["trajectory"],
        summary="由路径生成带时间轨迹",
        response_model=TimedTrajectoryOut,
        description=(
            "在关节空间路径上 densify 后做梯形或 S 曲线定时（coast/stop）。"
            "几何路径折线不变，但加密采样点与规划路点不同，因此**生成后自动做碰撞复核**"
            "（结果在 collision_verify）；也可用 POST .../trajectory/verify 手动再查。"
        ),
    )
    def plan_trajectory_generate(body: TrajectoryGenerateBody) -> dict[str, Any]:
        params = body.params.model_dump(exclude_none=True) if body.params else None
        traj = get_service().generate_trajectory(
            params_override=params,
            path=body.path,
            auto_verify=True,
            store=True,
            require_collision_ok=True,
        )
        return traj.to_dict(include_samples=body.include_samples)

    @app.post(
        "/api/plan/path-optimize",
        tags=["plan"],
        summary="R5 路径几何优化（定时之前）",
        description=(
            "对给定或最近规划路径做短路增强 / 碰撞约束光滑 / 简单势场拉远。"
            "不替代 densify+梯形定时；默认优化后重新赋时。碰撞为硬约束。"
        ),
    )
    def plan_path_optimize(body: PathOptimizeBody) -> dict[str, Any]:
        extra = dict(body.extra or {})
        if body.path_optimize is not None:
            extra["path_optimize"] = body.path_optimize
        return get_service().optimize_last_path(
            path=body.path,
            extra=extra,
            collision_resolution=body.collision_resolution,
            regenerate_trajectory=body.regenerate_trajectory,
        )

    @app.get(
        "/api/plan/last/path-optimize",
        tags=["plan"],
        summary="读取最近一次 R5 路径几何优化报告",
    )
    def plan_path_optimize_get() -> dict[str, Any]:
        return get_service().get_last_path_optimize()

    @app.post(
        "/api/plan/traj-optimize",
        tags=["plan"],
        summary="R9 CHOMP-lite 轨迹代价场优化（定时之前）",
        description=(
            "对给定或最近规划路径做光滑项 + EE↔AABB 软势场协变梯度下降。"
            "默认优化后重新赋时；碰撞为硬约束（失败回退）。"
        ),
    )
    def plan_traj_optimize(body: TrajOptimizeBody) -> dict[str, Any]:
        extra = dict(body.extra or {})
        if body.traj_optimize is not None:
            extra["traj_optimize"] = body.traj_optimize
        return get_service().optimize_last_traj(
            path=body.path,
            extra=extra,
            collision_resolution=body.collision_resolution,
            regenerate_trajectory=body.regenerate_trajectory,
        )

    @app.get(
        "/api/plan/last/traj-optimize",
        tags=["plan"],
        summary="读取最近一次 R9 CHOMP 优化报告",
    )
    def plan_traj_optimize_get() -> dict[str, Any]:
        return get_service().get_last_traj_optimize()

    @app.post(
        "/api/plan/topp-retime",
        tags=["plan"],
        summary="G9 TOPP 重赋时（固定几何；白盒）",
        description=(
            "对给定或最近规划路径做 TOPP-lite 或 TOPP-torque 重赋时；不改路点几何。"
            "method=topp_torque 时在 v/a 扫描后按对角动力学匀减速至 tau_max。"
            "支持 profile / compare_only / restore_baseline / check_executable。"
        ),
    )
    def plan_topp_retime(body: ToppRetimeBody) -> dict[str, Any]:
        params = {
            "method": body.method,
            "dynamics_source": body.dynamics_source,
            "tau_max": body.tau_max,
            "dynamics": body.dynamics,
            "profile": body.profile,
            "v_max": body.v_max,
            "a_max": body.a_max,
            "dt": body.dt,
            "densify_step": body.densify_step,
            "store": body.store,
            "compare_only": body.compare_only,
            "restore_baseline": body.restore_baseline,
            "snapshot_baseline": body.snapshot_baseline,
            "verify_collision": body.verify_collision,
            "check_executable": body.check_executable,
        }
        return get_service().topp_retime_last(
            path=body.path,
            params=params,
            include_samples=body.include_samples,
        )

    @app.get(
        "/api/plan/last/topp-retime",
        tags=["plan"],
        summary="读取最近一次 G9 TOPP 重赋时报告",
    )
    def plan_topp_retime_get() -> dict[str, Any]:
        return get_service().get_last_topp_retime()

    @app.post(
        "/api/plan/topp-retime/restore",
        tags=["plan"],
        summary="恢复 G9 前基线轨迹快照",
    )
    def plan_topp_retime_restore() -> dict[str, Any]:
        return get_service().restore_g9_baseline()

    @app.post(
        "/api/plan/optimize-compare",
        tags=["plan"],
        summary="R5/R9 一键对比（基线 / 仅R5 / R5+R9）",
        description=(
            "同种子各跑一遍，返回路点/长度/折角与 EE 折线，供三维叠画。"
            "activate 指定赋时回放用的方案。"
        ),
    )
    def plan_optimize_compare(body: OptimizeCompareBody) -> dict[str, Any]:
        params: dict[str, Any] = {
            "algorithm": body.algorithm or "bi_rrt",
            "seed": int(body.seed if body.seed is not None else 7),
            "max_iterations": int(body.max_iterations or 15000),
            "timeout_s": float(body.timeout_s or 60),
        }
        if body.extra:
            params["extra"] = dict(body.extra)
        return get_service().compare_path_optimizers(
            body.start,
            body.goal,
            params,
            activate=str(body.activate or "r5_r9"),
        )

    @app.get(
        "/api/plan/last/optimize-compare",
        tags=["plan"],
        summary="读取最近一次 R5/R9 对比摘要",
    )
    def plan_optimize_compare_get() -> dict[str, Any]:
        return get_service().get_last_optimize_compare()

    @app.get(
        "/api/plan/last/trajectory",
        tags=["trajectory"],
        summary="最近一次时间轨迹",
        response_model=TimedTrajectoryOut,
        description="查询参数 include_samples=false 时可省略大体积 samples。",
    )
    def plan_last_trajectory(include_samples: bool = True) -> dict[str, Any]:
        return get_service().get_last_trajectory(include_samples=include_samples)

    @app.get(
        "/api/plan/last/trajectory/verify",
        tags=["trajectory"],
        summary="读取最近一次轨迹碰撞复核结果",
        description="不重新检测；返回缓存的 collision_verify。尚无结果时 404。",
    )
    def plan_trajectory_verify_get() -> dict[str, Any]:
        return get_service().get_last_trajectory_verify()

    @app.post(
        "/api/plan/last/trajectory/verify",
        tags=["trajectory"],
        summary="手动复查轨迹碰撞",
        description=(
            "路径→轨迹后默认已自动复核 **timed 播放采样 + 邻接段**。"
            "本接口可手动再查。source=timed|densified|path；"
            "check_segments 控制是否检相邻采样之间的关节段。"
        ),
    )
    def plan_trajectory_verify(body: TrajectoryVerifyBody) -> dict[str, Any]:
        return get_service().verify_trajectory_collision(
            source=body.source,
            check_segments=body.check_segments,
            stride=body.stride,
            max_samples=body.max_samples,
            use_path=body.use_path,
            triggered_by="manual",
        )

    @app.get(
        "/api/plan/last/trajectory/executability",
        tags=["trajectory"],
        summary="读取最近一次可执行性检查（R3）",
        description="不重新检测；返回缓存。尚无结果时 404。",
    )
    def plan_trajectory_executability_get() -> dict[str, Any]:
        return get_service().get_last_executability()

    @app.post(
        "/api/plan/last/trajectory/executability",
        tags=["trajectory"],
        summary="名义层可执行性检查（R3 L1）",
        description=(
            "对最近 TimedTrajectory 检查软限位与 peak |qd|/|qdd|/jerk。"
            "可在 body 覆盖 v_lim/a_lim/j_lim 做收紧单测。"
        ),
    )
    def plan_trajectory_executability_post(
        body: TrajectoryExecutabilityBody,
    ) -> dict[str, Any]:
        return get_service().check_trajectory_executability(
            v_lim=body.v_lim,
            a_lim=body.a_lim,
            j_lim=body.j_lim,
            tol_frac=body.tol_frac,
            strict_jerk=body.strict_jerk,
            include_tt=False,
            store=True,
            triggered_by="manual",
        )

    @app.get(
        "/api/execution/adapters",
        tags=["execution"],
        summary="可用执行适配器",
        description="列出可将 TimedTrajectory 译为控制器命令流的 adapter（含协议摘要）。",
    )
    def execution_adapters() -> dict[str, Any]:
        return get_service().list_execution_adapters()

    @app.post(
        "/api/execution/preview",
        tags=["execution"],
        summary="Adapter 轨迹翻译预览",
        description=(
            "把最近一次 TimedTrajectory 翻译成指定机械臂控制器命令流（不连真机）。"
            "CS66：`cs66_servoj`→writeServoj；`cs66_trajectory`→writeTrajectoryPoint"
            "（可带 speed/acceleration）。"
        ),
    )
    def execution_preview(body: AdapterPreviewBody) -> dict[str, Any]:
        return get_service().preview_execution_adapter(
            body.adapter_id,
            include_commands=body.include_commands,
            max_commands=body.max_commands,
            seed_joints_rad=body.seed_joints_rad,
            servoj_time=body.servoj_time,
            tt_t=getattr(body, "tt_t", None),
            max_delta_deg=getattr(body, "max_delta_deg", None),
            stream_max_rad_s=body.stream_max_rad_s,
            blend_radius=body.blend_radius,
            waypoint_stride=body.waypoint_stride,
        )

    @app.post(
        "/api/execution/export",
        tags=["execution"],
        summary="拉模式：导出执行契约",
        description="给控臂客户端：commands + nominal。本服务不连臂。",
    )
    def execution_export(body: ExecutionExportBody) -> dict[str, Any]:
        return get_service().export_execution_contract(
            body.adapter_id,
            servoj_time=body.servoj_time,
            tt_t=getattr(body, "tt_t", None),
            max_delta_deg=getattr(body, "max_delta_deg", None),
            stream_max_rad_s=getattr(body, "stream_max_rad_s", None),
            blend_radius=body.blend_radius,
            waypoint_stride=body.waypoint_stride,
            max_commands=body.max_commands,
            require_executable=bool(getattr(body, "require_executable", False)),
        )

    @app.post(
        "/api/execution/executability",
        tags=["execution"],
        summary="方言可执行性检查（R3 L1+L2）",
        description=(
            "对最近轨迹做名义限幅检查，并可按 adapter（默认 ec616_tt）"
            "重采样检查 TT Δq / 流速率。供 arm-client 单测；服务端不连臂。"
        ),
    )
    def execution_executability(body: ExecutionExecutabilityBody) -> dict[str, Any]:
        return get_service().check_trajectory_executability(
            v_lim=body.v_lim,
            a_lim=body.a_lim,
            j_lim=body.j_lim,
            tol_frac=body.tol_frac,
            strict_jerk=body.strict_jerk,
            include_tt=bool(body.include_tt),
            adapter_id=body.adapter_id,
            tt_t=body.tt_t,
            max_delta_deg=body.max_delta_deg,
            stream_max_rad_s=body.stream_max_rad_s,
            store=True,
            triggered_by="manual",
        )

    @app.post(
        "/api/execution/sessions/analyze",
        tags=["execution"],
        summary="拉模式：整包交卷分析",
        description="客户端执行并记录后，提交 measured（可选带回 nominal）得到报告。",
    )
    def execution_sessions_analyze(body: ExecutionAnalyzeBody) -> dict[str, Any]:
        return get_service().analyze_execution_session(
            measured=body.measured,
            nominal=body.nominal,
            adapter_id=body.adapter_id,
            thresholds={
                "e_max_deg": body.e_max_deg,
                "lag_max_s": body.lag_max_s,
                "fault_debounce": body.fault_debounce,
            },
            stop_reason=body.stop_reason,
            servoj_time=body.servoj_time,
            blend_radius=body.blend_radius,
            waypoint_stride=body.waypoint_stride,
            meta=body.meta,
        )

    @app.post(
        "/api/execution/sessions",
        tags=["execution"],
        summary="推模式①：开跟踪会话",
        description=(
            "绑定当前轨迹的 nominal（及可选 commands），返回 session_id。"
            "随后调用 telemetry / complete。本服务不连臂。"
        ),
    )
    def execution_sessions_open(body: ExecutionSessionOpenBody) -> dict[str, Any]:
        return get_service().open_tracking_session(
            body.adapter_id,
            thresholds={
                "e_max_deg": body.e_max_deg,
                "lag_max_s": body.lag_max_s,
                "fault_debounce": body.fault_debounce,
            },
            servoj_time=body.servoj_time,
            blend_radius=body.blend_radius,
            waypoint_stride=body.waypoint_stride,
            include_commands=body.include_commands,
        )

    @app.post(
        "/api/execution/sessions/{session_id}/telemetry",
        tags=["execution"],
        summary="推模式②：上行遥测",
        description="批量追加实测帧（至少 t + q_rad[6]）。会话 done 后写入返回 409。",
    )
    def execution_sessions_telemetry(
        session_id: str, body: ExecutionTelemetryBody
    ) -> dict[str, Any]:
        return get_service().push_tracking_telemetry(session_id, body.frames)

    @app.get(
        "/api/execution/sessions/{session_id}",
        tags=["execution"],
        summary="推模式③：会话快照",
        description="返回 phase / n_nominal / n_measured / report（若已 complete）。",
    )
    def execution_sessions_get(session_id: str) -> dict[str, Any]:
        return get_service().get_tracking_session(session_id)

    @app.post(
        "/api/execution/sessions/{session_id}/complete",
        tags=["execution"],
        summary="推模式④：结束并分析",
        description="与拉模式共用 analyze_tracking，返回最终 report。急停执行仍在客户端。",
    )
    def execution_sessions_complete(
        session_id: str, body: ExecutionSessionCompleteBody
    ) -> dict[str, Any]:
        return get_service().complete_tracking_session(
            session_id,
            stop_reason=body.stop_reason,
            measured=body.measured,
        )

    @app.post(
        "/api/execution/play",
        tags=["execution"],
        summary="Mock 演示：开环试运行",
        description=(
            "仅 dry_run Mock（Sink+Feedback），用于 UI/协议演示。"
            "真机请用拉 export+analyze 或推 sessions 四接口；dry_run=false → 501。"
        ),
    )
    def execution_play(body: ExecutionPlayBody) -> dict[str, Any]:
        thresholds = {
            "e_max_deg": body.e_max_deg,
            "lag_max_s": body.lag_max_s,
            "fault_debounce": body.fault_debounce,
            "tick_hz": body.tick_hz,
        }
        mock = {
            "lag_s": body.mock_lag_s or 0.0,
            "noise_rad": body.mock_noise_rad or 0.0,
            "inject_estop_at_s": body.mock_inject_estop_at_s,
            "inject_protective_at_s": body.mock_inject_protective_at_s,
            "drop_after_s": body.mock_drop_after_s,
        }
        return get_service().play_execution(
            body.adapter_id,
            dry_run=body.dry_run,
            thresholds=thresholds,
            mock=mock,
            servoj_time=body.servoj_time,
            blend_radius=body.blend_radius,
            waypoint_stride=body.waypoint_stride,
        )

    @app.post(
        "/api/execution/stop",
        tags=["execution"],
        summary="停止执行会话（急停）",
    )
    def execution_stop(body: ExecutionStopBody) -> dict[str, Any]:
        return get_service().stop_execution(body.reason)

    @app.get(
        "/api/execution/status",
        tags=["execution"],
        summary="执行会话快照",
    )
    def execution_status() -> dict[str, Any]:
        return get_service().execution_status()

    @app.get(
        "/api/execution/stream",
        tags=["execution"],
        summary="执行监视 SSE",
        description="事件：status / tick / fault / done（text/event-stream）。",
    )
    def execution_stream() -> StreamingResponse:
        from arm_planner.adapters.session import get_execution_session

        session = get_execution_session()
        q = session.subscribe()

        def gen():
            try:
                idle = 0
                while True:
                    if q:
                        ev = q.popleft()
                        idle = 0
                        yield f"data: {json.dumps(ev, ensure_ascii=False)}\n\n"
                        if ev.get("type") == "done":
                            break
                    else:
                        idle += 1
                        if idle > 600:  # ~60s with 0.1 sleep → keep-alive then end if idle forever
                            # still send keepalive comments while running
                            st = session.get_status()
                            if not st.get("running") and st.get("phase") in {
                                "idle",
                                "done",
                                "stopped",
                            }:
                                yield f"data: {json.dumps({'type': 'status', 'payload': st}, ensure_ascii=False)}\n\n"
                                break
                            yield ": keepalive\n\n"
                            idle = 0
                        time.sleep(0.1)
            finally:
                session.unsubscribe(q)

        return StreamingResponse(
            gen(),
            media_type="text/event-stream",
            headers={
                "Cache-Control": "no-cache",
                "Connection": "keep-alive",
                "X-Accel-Buffering": "no",
            },
        )

    @app.post("/api/plan/cancel", tags=["plan"], summary="取消正在进行的规划")
    def plan_cancel() -> dict[str, Any]:
        get_service().request_cancel()
        return {"ok": True}

    @app.post("/api/plan/compare", tags=["plan"], summary="多算法对比")
    def plan_compare(body: CompareBody) -> dict[str, Any]:
        result = get_service().run_compare(
            body.algorithms, body.start, body.goal, _params_dict(body.params)
        )
        return result.to_dict()

    @app.get("/api/plan/compare/last", tags=["plan"], summary="最近一次对比结果")
    def compare_last() -> dict[str, Any]:
        last = get_service().last_compare
        if last is None:
            raise ServiceError("not_found", "尚无对比结果", 404)
        return last.to_dict()

    @app.post(
        "/api/plan/compare/select",
        tags=["plan"],
        summary="切换当前查看的对比算法结果",
        description=(
            "将选定 run 设为 last_result，并按当前轨迹默认参数重新生成时间轨迹。"
            "algorithm / job_id / index 三选一。"
        ),
    )
    def compare_select(body: CompareSelectBody) -> dict[str, Any]:
        result = get_service().select_compare_run(
            algorithm=body.algorithm,
            job_id=body.job_id,
            index=body.index,
        )
        return result.to_dict()

    @app.post("/api/plan/export/png", tags=["plan"], summary="导出规划 PNG")
    def export_png(body: ExportBody) -> dict[str, Any]:
        svc = get_service()
        result = svc.last_result
        if result is None:
            raise ServiceError("not_found", "尚无规划结果", 404)
        if body.job_id and body.job_id != result.job_id:
            raise ServiceError("not_found", "job_id 不匹配最近结果", 404)
        files = export_plan_pngs(result, views=body.views)
        return {"ok": True, "files": files}

    @app.post(
        "/api/plan/export/json",
        tags=["plan"],
        summary="导出规划结果 JSON",
        description=(
            "将最近 PlanResult（可选附带 TimedTrajectory）写入用户 exports 目录，"
            "返回文件路径。"
        ),
    )
    def export_json(body: ExportJsonBody) -> dict[str, Any]:
        return get_service().export_plan_json(
            job_id=body.job_id,
            include_trajectory=body.include_trajectory,
            include_samples=body.include_samples,
        )

    @app.post(
        "/api/plan/export/demo-pack",
        tags=["plan"],
        summary="导出演示包 ZIP",
        description="打包 plan.json、可选 PNG 与最近 playback MP4，响应体为 zip 附件。",
        response_model=None,
        responses={200: {"content": {"application/zip": {}}, "description": "演示包"}},
    )
    def export_demo_pack(body: Optional[ExportJsonBody] = None) -> FileResponse:
        meta = get_service().export_demo_pack(
            job_id=(body.job_id if body is not None else None)
        )
        path = Path(meta["path"])
        return FileResponse(
            path,
            media_type="application/zip",
            filename=path.name,
            headers={
                "X-Demo-Pack-Members": ",".join(meta.get("members") or []),
                "X-Demo-Pack-Job-Id": str(meta.get("job_id") or ""),
            },
        )

    @app.get(
        "/api/plan/video/cameras",
        tags=["plan"],
        summary="录像机位预设",
        description="返回 iso/front/side/top/rear 等机位 elev/azim/dist。",
    )
    def video_cameras() -> dict[str, Any]:
        from arm_planner.viz.video_export import list_camera_presets

        return {"ok": True, "cameras": list_camera_presets()}

    @app.post(
        "/api/plan/last/video/meta",
        tags=["plan"],
        summary="多机位录像（元数据，不下载）",
        description=(
            "按最近规划的路径或时间轨迹离线渲染 MP4，写入 exports 目录，"
            "返回 path / duration / cameras 等元数据（文件不作为响应体）。"
        ),
        response_model=None,
    )
    def record_video_meta(body: VideoRecordBody, request: Request) -> dict[str, Any]:
        return get_service().record_playback_video(
            source=body.source,
            speed=body.speed,
            fps=body.fps,
            width=body.width,
            height=body.height,
            cameras=body.cameras,
            layout=body.layout,
            show_path=body.show_path,
            show_traj=body.show_traj,
            max_duration_s=body.max_duration_s,
            job_id=body.job_id,
            base_url=str(request.base_url).rstrip("/"),
            prefer_canvas=True,
        )

    @app.post(
        "/api/plan/last/video",
        tags=["plan"],
        summary="多机位录像并下载 MP4",
        description=(
            "参数：source(trajectory|path)、speed、fps、width/height、"
            "cameras（预设名或自定义 elev/azim/dist，最多 4）、"
            "layout(grid|sequence)、show_path/show_traj、max_duration_s。"
            "成功时响应体为 video/mp4 附件。"
        ),
        response_model=None,
        responses={
            200: {
                "content": {"video/mp4": {}},
                "description": "MP4 视频文件",
            }
        },
    )
    def record_video_download(body: VideoRecordBody, request: Request) -> FileResponse:
        meta = get_service().record_playback_video(
            source=body.source,
            speed=body.speed,
            fps=body.fps,
            width=body.width,
            height=body.height,
            cameras=body.cameras,
            layout=body.layout,
            show_path=body.show_path,
            show_traj=body.show_traj,
            max_duration_s=body.max_duration_s,
            job_id=body.job_id,
            base_url=str(request.base_url).rstrip("/"),
            prefer_canvas=True,
        )
        path = Path(meta["path"])
        if not path.is_file():
            raise ServiceError("export_failed", "视频文件未生成", 500)
        fname = path.name
        return FileResponse(
            path,
            media_type="video/mp4",
            filename=fname,
            headers={
                "X-Video-Job-Id": str(meta.get("job_id") or ""),
                "X-Video-Duration-S": str(meta.get("duration_s") or ""),
                "X-Video-Cameras": ",".join(meta.get("cameras") or []),
                "X-Video-Renderer": str(meta.get("renderer") or "pyvista_mesh"),
            },
        )

    @app.post(
        "/api/plan/video/from_canvas",
        tags=["plan"],
        summary="将画布抓取的 JPEG 帧编码为 MP4",
        description=(
            "JSON：{fps, job_id?, frames:[base64 JPEG...]}。"
            "用于 GUI 对 Three.js 画布所见即所得录像后下载。"
        ),
        response_model=None,
        responses={200: {"content": {"video/mp4": {}}, "description": "MP4"}},
    )
    def video_from_canvas(body: dict[str, Any]) -> FileResponse:
        import base64

        import numpy as np

        from arm_planner.viz.video_export import encode_rgb_frames_to_video

        frames_b64 = body.get("frames") or []
        if not isinstance(frames_b64, list) or not frames_b64:
            raise ServiceError("bad_request", "缺少画布帧 frames[]", 400)
        fps = float(body.get("fps") or 24)
        job_id = str(body.get("job_id") or "canvas")
        try:
            import cv2
        except ImportError as exc:
            raise ServiceError("export_failed", "需要 opencv-python", 500) from exc
        rgb_list: list[Any] = []
        for item in frames_b64:
            if not isinstance(item, str) or not item:
                continue
            raw_s = item.split(",", 1)[-1] if item.startswith("data:") else item
            try:
                raw = base64.b64decode(raw_s)
            except Exception:
                continue
            arr = np.frombuffer(raw, dtype=np.uint8)
            bgr = cv2.imdecode(arr, cv2.IMREAD_COLOR)
            if bgr is None:
                continue
            rgb_list.append(cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB))
        if not rgb_list:
            raise ServiceError("bad_request", "无法解码画布帧", 400)
        try:
            meta = encode_rgb_frames_to_video(rgb_list, fps=fps, job_id=job_id)
        except Exception as exc:  # noqa: BLE001
            raise ServiceError("export_failed", str(exc), 500) from exc
        path = Path(meta["path"])
        return FileResponse(
            path,
            media_type="video/mp4",
            filename=path.name,
            headers={
                "X-Video-Duration-S": str(meta.get("duration_s") or ""),
                "X-Video-Renderer": "canvas",
            },
        )

    # ---- model ----
    @app.get("/api/model", tags=["model"], summary="当前机械臂摘要")
    def get_model() -> dict[str, Any]:
        svc = get_service()
        robot = svc.robot
        if robot is None:
            raise ServiceError("not_found", "未加载机械臂模型", 404)
        out = robot.summary().to_dict()
        demo = svc.get_r5_demo_poses()
        if demo.get("ok"):
            out["r5_demo_start_q"] = demo["start_q"]
            out["r5_demo_goal_q"] = demo["goal_q"]
        return out

    @app.get(
        "/api/model/r5-demo",
        tags=["model"],
        summary="R5 演示起终点（来自 robot.yaml / 构型 meta）",
    )
    def get_r5_demo() -> dict[str, Any]:
        return get_service().get_r5_demo_poses()

    @app.post("/api/model/load", tags=["model"], summary="从 YAML 加载机械臂")
    def model_load(body: PathBody) -> dict[str, Any]:
        return get_service().load_robot(body.path)

    @app.post("/api/model/preview_fk", tags=["model"], summary="预览 FK（含工具可视化）")
    def model_preview_fk(body: PreviewBody) -> dict[str, Any]:
        return get_service().preview_fk(body.q)

    @app.post(
        "/api/model/path_fk",
        tags=["model"],
        summary="关节路径批量 FK（EE 折线，供 R8/叠画）",
    )
    def model_path_fk(body: PathFkBody) -> dict[str, Any]:
        return get_service().path_fk(body.path)

    @app.post(
        "/api/model/joint_convert",
        tags=["model"],
        summary="machine ↔ URDF 关节角转换（R8 同步公式）",
        description=(
            "与画布 paintUrdfJoints / RViz sync·pull_path 同一公式："
            "`machine_to_urdf` → q_urdf=sign*(q_machine-offset)；"
            "`urdf_to_machine` → q_machine=sign*q_urdf+offset。"
            "省略 offset/signs 时使用当前构型 viz 标定。"
        ),
    )
    def model_joint_convert(body: JointConvertBody) -> dict[str, Any]:
        return get_service().joint_convert(
            direction=str(body.direction),
            q=list(body.q) if body.q is not None else None,
            path=[list(row) for row in body.path] if body.path else None,
            joint_offset_rad=(
                list(body.joint_offset_rad)
                if body.joint_offset_rad is not None
                else None
            ),
            joint_signs=(
                list(body.joint_signs) if body.joint_signs is not None else None
            ),
        )

    @app.post("/api/model/fk", tags=["model"], summary="正运动学 FK")
    def model_fk(body: PreviewBody) -> dict[str, Any]:
        return get_service().fk_pose(body.q)

    @app.post("/api/model/ik", tags=["model"], summary="逆运动学 IK")
    def model_ik(body: PoseBody) -> dict[str, Any]:
        return get_service().ik_pose(body.xyz, body.rpy, body.seed_q)

    @app.get("/api/model/tool", tags=["model"], summary="读取末端工具碰撞配置")
    def get_tool() -> dict[str, Any]:
        return get_service().get_tool()

    @app.put("/api/model/tool", tags=["model"], summary="设置末端工具碰撞配置")
    def put_tool(body: ToolBody) -> dict[str, Any]:
        return get_service().set_tool(body.model_dump())

    @app.get(
        "/api/model/calibration",
        tags=["model"],
        summary="R6：读取标定快照（viz / TCP / 惯性审计）",
    )
    def get_calibration() -> dict[str, Any]:
        return get_service().get_calibration()

    @app.post(
        "/api/model/calibration/fk-check",
        tags=["model"],
        summary="R6：模型法兰 / flange×TCP 与实测对比",
    )
    def calibrate_fk_check(body: CalibrateFkBody) -> dict[str, Any]:
        return get_service().calibrate_fk_check(
            body.q,
            measured_xyz=body.measured_xyz,
            measured_rpy=body.measured_rpy,
            tcp=body.tcp,
            measured_flange=body.measured_flange,
            measured_tcp=body.measured_tcp,
        )

    @app.put(
        "/api/model/calibration/viz",
        tags=["model"],
        summary="R6：写入 viz 偏移（可选持久化）",
    )
    def put_viz_calibration(body: VizCalibBody) -> dict[str, Any]:
        data = body.model_dump(exclude={"persist"}, exclude_none=True)
        return get_service().set_viz_calibration(data, persist=bool(body.persist))

    @app.post(
        "/api/model/calibration/persist",
        tags=["model"],
        summary="R6：将当前 viz+TCP 写入构型 calibration.yaml",
    )
    def persist_calibration() -> dict[str, Any]:
        path = get_service().persist_calibration()
        return {"ok": True, "persisted_to": path}

    @app.post(
        "/api/model/dynamics/record/start",
        tags=["model"],
        summary="G11：开始动力学采样缓冲",
    )
    def dynamics_record_start() -> dict[str, Any]:
        return get_service().dynamics_record_start()

    @app.post(
        "/api/model/dynamics/record/stop",
        tags=["model"],
        summary="G11：停止动力学采样",
    )
    def dynamics_record_stop() -> dict[str, Any]:
        return get_service().dynamics_record_stop()

    @app.post(
        "/api/model/dynamics/record/samples",
        tags=["model"],
        summary="G11：推送动力学采样帧",
    )
    def dynamics_record_samples(body: DynamicsRecordSamplesBody) -> dict[str, Any]:
        rows = [s.model_dump() for s in body.samples]
        return get_service().dynamics_push_samples(rows)

    @app.post(
        "/api/model/dynamics/excitation",
        tags=["model"],
        summary="G11：专用多正弦激励轨迹（限位/v·a 封顶 + 碰撞复核）",
    )
    def dynamics_excitation(body: DynamicsExcitationBody) -> dict[str, Any]:
        return get_service().dynamics_build_excitation(
            center_q=body.center_q,
            approach_from=body.approach_from,
            intensity=body.intensity,
            duration_s=body.duration_s,
            dt=body.dt,
            amplitude_rad=body.amplitude_rad,
            omega_rad_s=body.omega_rad_s,
            phase_rad=body.phase_rad,
            v_max=body.v_max,
            a_max=body.a_max,
            limit_margin_deg=body.limit_margin_deg,
            include_approach=body.include_approach,
            approach_duration_s=body.approach_duration_s,
            include_return=body.include_return,
            return_duration_s=body.return_duration_s,
            require_collision_ok=body.require_collision_ok,
            store=body.store,
        )

    @app.post(
        "/api/model/dynamics/identify",
        tags=["model"],
        summary="G11：OLS/RLS 动力学辨识",
    )
    def dynamics_identify(body: DynamicsIdentifyBody) -> dict[str, Any]:
        samples = [s.model_dump() for s in body.samples] if body.samples else None
        return get_service().dynamics_identify(
            samples=samples,
            method=body.method,
            tau_unit=body.tau_unit,
            include_gravity=body.include_gravity,
            persist=body.persist,
            dry_run=body.dry_run,
        )

    @app.get(
        "/api/model/dynamics/params",
        tags=["model"],
        summary="G11：读取动力学参数（内存 + dynamics.yaml）",
    )
    def get_dynamics_params() -> dict[str, Any]:
        return get_service().get_dynamics_params()

    @app.put(
        "/api/model/dynamics/params",
        tags=["model"],
        summary="G11：写入动力学参数",
    )
    def put_dynamics_params(body: DynamicsParamsPutBody) -> dict[str, Any]:
        payload = body.model_dump(exclude_none=True)
        persist = bool(payload.pop("persist", True))
        return get_service().set_dynamics_params(payload, persist=persist)

    # ---- scene ----
    @app.get("/api/scene", tags=["scene"], summary="当前场景")
    def get_scene() -> dict[str, Any]:
        return get_service().scene.to_dict()

    @app.put(
        "/api/scene",
        tags=["scene"],
        summary="整表写回场景",
        response_model=SceneWriteOut,
        description=(
            "写回 frame / collision_mode / obstacles[]。"
            "默认 persist=true，写入当前构型的用户覆盖 scene.yaml；"
            "persist=false 仅改内存。"
        ),
    )
    def put_scene(body: SceneBody, persist: bool = True) -> dict[str, Any]:
        return get_service().set_scene(body.model_dump(), persist=persist)

    @app.post("/api/scene/load", tags=["scene"], summary="从 YAML 加载场景")
    def scene_load(body: PathBody) -> dict[str, Any]:
        return get_service().load_scene(body.path)

    @app.post(
        "/api/scene/reload-builtin",
        tags=["scene"],
        summary="恢复当前构型的内置场景",
        description=(
            "忽略用户覆盖，优先恢复当前 catalog 场景（或构型 default 场景）；"
            "否则回退到打包 scene_*.yaml。默认写回覆盖文件。"
        ),
    )
    def scene_reload_builtin(persist: bool = True) -> dict[str, Any]:
        return get_service().reload_builtin_scene(persist=persist)

    @app.get(
        "/api/scene/catalog",
        tags=["scene"],
        summary="构型下的命名场景与起终点对目录",
        description=(
            "层级：构型 → 多障碍场景 → 每场景多组 start/goal。"
            "返回 label、description、pose_pairs，供列表切换与快速配置。"
        ),
    )
    def scene_catalog(profile_id: Optional[str] = None) -> dict[str, Any]:
        return get_service().get_scenes_catalog(profile_id)

    @app.post(
        "/api/scene/catalog/apply",
        tags=["scene"],
        summary="切换并应用命名场景",
        description="按 scene_id 加载障碍布局；可选返回该场景默认起终点对。",
    )
    def scene_catalog_apply(body: SceneCatalogApplyBody) -> dict[str, Any]:
        return get_service().apply_catalog_scene(
            body.scene_id,
            persist=bool(body.persist),
            allow_default=not bool(body.scene_id),
            apply_default_pose=bool(body.apply_default_pose),
        )

    @app.post(
        "/api/scene/pose-pair",
        tags=["scene"],
        summary="取场景下的命名起终点对",
        description=(
            "仿「载入演示起终点」：点选某场景下的 pose_pair_id，"
            "返回 start_q/goal_q（及可选 seed），由前端写入规划栏。"
        ),
    )
    def scene_pose_pair(body: ScenePosePairBody) -> dict[str, Any]:
        return get_service().get_catalog_pose_pair(body.scene_id, body.pose_pair_id)

    # ---- runtime ----
    def _profiles() -> list[dict[str, Any]]:
        from arm_planner.runtime.profiles import list_all_profiles

        return list_all_profiles()

    def _load_profile(profile_id: str) -> dict[str, Any]:
        from arm_planner.paths import profile_config_dir
        from arm_planner.runtime.profiles import (
            builtin_bundle_paths,
            get_profile_meta,
            user_bundle_paths,
        )

        meta = get_profile_meta(profile_id)
        if meta is None:
            raise ServiceError("unknown_profile", f"未知构型: {profile_id}", 404)
        svc = get_service()
        try:
            if meta.get("builtin"):
                robot_yaml, scene_yaml, plan_yaml = builtin_bundle_paths(profile_id)
            else:
                robot_yaml, scene_yaml, plan_yaml = user_bundle_paths(profile_id)
        except (KeyError, FileNotFoundError) as exc:
            raise ServiceError("unknown_profile", f"未知构型: {profile_id}", 404) from exc
        loaded = svc.load_examples_bundle(
            robot_yaml,
            scene_yaml,
            plan_yaml,
            profile_id=profile_id,
        )
        # Bind default catalog scene id so UI list + pose pairs match.
        try:
            cat = svc.get_scenes_catalog(profile_id)
            default_sid = cat.get("default_scene")
            if default_sid:
                svc.set_current_scene_id(str(default_sid))
        except Exception:
            cat = None
        override = profile_config_dir(profile_id) / "scene.yaml"
        # Ensure GUI always sees demo poses even if catalog was stale.
        demo = svc.get_r5_demo_poses()
        profile_out = dict(meta)
        if demo.get("ok"):
            profile_out["r5_demo_start_q"] = demo["start_q"]
            profile_out["r5_demo_goal_q"] = demo["goal_q"]
        return {
            "profile": profile_out,
            "loaded": loaded,
            "scene_override": str(override) if override.exists() else None,
            "r5_demo": demo,
            "scenes_catalog": cat,
        }

    @app.get("/api/runtime/profiles", tags=["runtime"], summary="列出可用构型")
    def list_profiles() -> dict[str, Any]:
        from arm_planner.paths import read_last_profile_id

        items = _profiles()
        default_id = next((p["id"] for p in items if p.get("default")), items[0]["id"])
        last_id = read_last_profile_id()
        ids = {p["id"] for p in items}
        if last_id not in ids:
            last_id = None
        return {
            "profiles": items,
            "default": default_id,
            "last": last_id,
            "startup": last_id or default_id,
        }

    @app.post(
        "/api/runtime/profiles",
        tags=["runtime"],
        summary="创建机械臂构型",
        description=(
            "按 DH/MDH 参数（或 from_path 导入 robot.yaml）创建**用户构型**，"
            "持久化到用户目录 `configs/user_profiles/<id>/`，"
            "随后可被 `GET/POST /api/runtime/profiles` 与 `load-profile` 使用。"
            "不可覆盖内置 `demo_6r` / `elite_cs66` / `elite_ec616`。"
        ),
    )
    def create_profile(body: CreateRobotProfileBody) -> dict[str, Any]:
        from arm_planner.runtime.profiles import create_user_profile

        payload = body.model_dump()
        try:
            created = create_user_profile(
                payload, overwrite=bool(payload.get("overwrite"))
            )
        except ValueError as exc:
            raise ServiceError("validation_error", str(exc), 400) from exc
        except FileExistsError as exc:
            raise ServiceError("conflict", str(exc), 409) from exc
        except PermissionError as exc:
            raise ServiceError("forbidden", str(exc), 403) from exc
        except FileNotFoundError as exc:
            raise ServiceError("not_found", str(exc), 404) from exc
        except Exception as exc:
            raise ServiceError("validation_error", f"构型无效: {exc}", 400) from exc

        out: dict[str, Any] = {"ok": True, "created": created}
        if body.activate:
            out["activated"] = _load_profile(created["id"])
        return out

    @app.delete(
        "/api/runtime/profiles/{profile_id}",
        tags=["runtime"],
        summary="删除用户机械臂构型",
        description="仅可删除用户创建的构型；内置 demo_6r / elite_cs66 / elite_ec616 不可删。",
    )
    def delete_profile(profile_id: str) -> dict[str, Any]:
        from arm_planner.runtime.profiles import delete_user_profile

        try:
            return delete_user_profile(profile_id)
        except ValueError as exc:
            raise ServiceError("validation_error", str(exc), 400) from exc
        except PermissionError as exc:
            raise ServiceError("forbidden", str(exc), 403) from exc
        except FileNotFoundError as exc:
            raise ServiceError("unknown_profile", str(exc), 404) from exc

    def _adapter_view(profile_id: str, stored: dict[str, Any]) -> dict[str, Any]:
        from arm_planner.adapters.registry import describe_adapter

        opts = {k: v for k, v in stored.items() if k != "adapter_id"}
        resolved = describe_adapter(str(stored["adapter_id"]), **opts)
        return {
            "ok": True,
            "profile_id": profile_id,
            "adapter": stored,
            "resolved": resolved,
        }

    @app.put(
        "/api/runtime/profiles/{profile_id}/adapter",
        tags=["runtime"],
        summary="为用户构型上传 adapter 绑定",
        description=(
            "把已注册的 execution adapter（及 robot_ip / primary_port 等参数）写到该用户构型。"
            "不接受可执行插件。随后省略 adapter_id 的 /api/execution/* 会使用这份绑定。"
            "内置构型不可写。"
        ),
    )
    def put_profile_adapter(profile_id: str, body: ProfileAdapterBody) -> dict[str, Any]:
        from arm_planner.runtime.profiles import set_user_profile_adapter

        try:
            saved = set_user_profile_adapter(profile_id, body.model_dump())
        except ValueError as exc:
            raise ServiceError("validation_error", str(exc), 400) from exc
        except PermissionError as exc:
            raise ServiceError("forbidden", str(exc), 403) from exc
        except FileNotFoundError as exc:
            raise ServiceError("unknown_profile", str(exc), 404) from exc
        return _adapter_view(saved["profile_id"], saved["adapter"])

    @app.get(
        "/api/runtime/profiles/{profile_id}/adapter",
        tags=["runtime"],
        summary="读取用户构型已上传的 adapter",
    )
    def get_profile_adapter(profile_id: str) -> dict[str, Any]:
        from arm_planner.runtime.profiles import get_profile_meta

        meta = get_profile_meta(profile_id)
        if meta is None:
            raise ServiceError("unknown_profile", f"未知构型: {profile_id}", 404)
        stored = meta.get("adapter")
        if not isinstance(stored, dict) or not stored.get("adapter_id"):
            raise ServiceError(
                "not_found",
                f"构型 {profile_id} 尚未上传 adapter",
                404,
            )
        return _adapter_view(profile_id, stored)

    @app.get(
        "/api/runtime/adapter",
        tags=["runtime"],
        summary="当前已加载构型的 adapter 绑定",
    )
    def get_active_adapter() -> dict[str, Any]:
        svc = get_service()
        pid = svc.current_profile_id
        if not pid:
            raise ServiceError("model_not_loaded", "尚未加载构型", 400)
        binding = svc.profile_adapter_binding()
        if not binding:
            return {
                "ok": True,
                "profile_id": pid,
                "adapter": None,
                "resolved": None,
            }
        return _adapter_view(pid, binding)

    @app.post(
        "/api/scene/reset",
        tags=["scene"],
        summary="恢复当前构型的内置场景（清除用户覆盖）",
    )
    def scene_reset() -> dict[str, Any]:
        from arm_planner.paths import profile_config_dir

        svc = get_service()
        pid = svc.current_profile_id or "elite_ec616"
        override = profile_config_dir(pid) / "scene.yaml"
        if override.exists():
            try:
                override.unlink()
            except OSError as exc:
                raise ServiceError("persist_failed", f"无法删除覆盖文件: {exc}", 500) from exc
        # Reload builtin for this profile
        return _load_profile(pid)

    @app.post("/api/runtime/load-profile", tags=["runtime"], summary="加载构型包")
    def load_profile(body: ProfileBody) -> dict[str, Any]:
        return _load_profile(body.id)

    @app.post(
        "/api/runtime/load-case",
        tags=["runtime"],
        summary="从案例目录加载 robot/scene/defaults",
        description=(
            "对应 CLI `--case` / `load_case_dir`："
            "目录内 robot.yaml、scene.yaml、plan_defaults.yaml（存在则加载）。"
        ),
    )
    def load_case(body: CaseDirBody) -> dict[str, Any]:
        from pathlib import Path as _Path

        case = _Path(body.path)
        if not case.is_dir():
            raise ServiceError("not_found", f"案例目录不存在: {body.path}", 404)
        loaded = get_service().load_case_dir(case)
        if not loaded:
            raise ServiceError(
                "validation_error",
                "目录内未找到 robot.yaml / scene.yaml / plan_defaults.yaml",
                400,
            )
        return {"ok": True, "path": str(case.resolve()), "loaded": loaded}

    @app.post("/api/runtime/load-examples", tags=["runtime"], summary="加载示例 6R（兼容）")
    def load_examples() -> dict[str, Any]:
        return _load_profile("demo_6r")

    @app.post("/api/runtime/load-cs66", tags=["runtime"], summary="加载 CS66（兼容）")
    def load_cs66() -> dict[str, Any]:
        return _load_profile("elite_cs66")

    @app.post("/api/runtime/load-ec616", tags=["runtime"], summary="加载 EC616（兼容）")
    def load_ec616() -> dict[str, Any]:
        return _load_profile("elite_ec616")

    @app.get(
        "/api/runtime/planner-backend",
        tags=["runtime"],
        summary="查询规划后端（python / native）",
    )
    def get_planner_backend() -> dict[str, Any]:
        return get_service().get_planner_backend()

    @app.put(
        "/api/runtime/planner-backend",
        tags=["runtime"],
        summary="切换规划后端",
        description="python=当前纯 Python 实现；native=C++ 扩展（需已编译 arm_planner_native.pyd）。",
    )
    def put_planner_backend(body: dict[str, Any]) -> dict[str, Any]:
        return get_service().set_planner_backend(str(body.get("backend") or "python"))

    @app.get("/api/runtime/models-status", tags=["runtime"], summary="外部模型资源状态")
    def models_status() -> dict[str, Any]:
        from arm_planner.paths_models import models_mount_dir, resolve_ec616_models_dir
        from arm_planner.runtime.assets import SESSION_ASSETS

        root = models_mount_dir()
        return {
            "mounted": root is not None,
            "path": str(root) if root else None,
            "cs66_urdf": "/models/cs66/cs66.urdf"
            if root and (root / "cs66" / "cs66.urdf").is_file()
            else None,
            "ec616_urdf": "/models/ec616/ec616.urdf"
            if resolve_ec616_models_dir() is not None
            or (root and (root / "ec616" / "ec616.urdf").is_file())
            else None,
            "session_asset_roots": SESSION_ASSETS.roots(),
        }

    @app.get(
        "/api/runtime/assets/{root_id}/{rel_path:path}",
        tags=["runtime"],
        summary="读取会话内临时模型资源（load-case / mesh_paths 注册）",
        response_class=FileResponse,
    )
    def runtime_asset(root_id: str, rel_path: str) -> FileResponse:
        from arm_planner.runtime.assets import SESSION_ASSETS

        try:
            path = SESSION_ASSETS.resolve(root_id, rel_path)
        except FileNotFoundError as exc:
            raise ServiceError("not_found", str(exc), 404) from exc
        except PermissionError as exc:
            raise ServiceError("forbidden", str(exc), 403) from exc
        return FileResponse(path)

    @app.post("/api/runtime/apply-config", tags=["runtime"], summary="热切换配置并重启")
    def apply_config(body: PathBody) -> dict[str, Any]:
        from arm_planner.runtime.reexec import schedule_reexec

        try:
            return schedule_reexec(body.path)
        except ValueError as exc:
            raise ServiceError("config_invalid", str(exc), 400) from exc

    # ---- R8 MoveIt (Linux Foxy · dedicated REST + recipes) ----
    def _r8_kwargs(
        body: R8ParamsBody | R8Body,
        *,
        action: str | None = None,
    ) -> dict[str, Any]:
        from arm_planner.r8 import get_r8_bridge

        br = get_r8_bridge()
        if body.workspace:
            br.set_workspace(body.workspace)
        act = action or getattr(body, "action", None)
        kw: dict[str, Any] = {
            "planning_time": body.planning_time,
            "out_path": body.out_path,
            "compare_out": body.compare_out,
            "planner_base": body.planner_base,
            "planner_id": body.planner_id,
            "use_rviz": body.use_rviz,
            "force_relaunch": body.force_relaunch,
        }
        if body.timeout_s is not None:
            kw["timeout_s"] = body.timeout_s
        if body.start is not None:
            kw["start"] = list(body.start)
        if body.goal is not None:
            kw["goal"] = list(body.goal)
        if getattr(body, "motion_plan", None):
            kw["motion_plan"] = dict(body.motion_plan)
        if getattr(body, "latched_path", None):
            kw["latched_path"] = body.latched_path
        # Scene sync: explicit obstacles win; else pull live Planner scene
        if body.obstacles is not None:
            kw["obstacles"] = list(body.obstacles)
        elif body.sync_scene and act in ("plan", "compare", "sync", "launch"):
            try:
                # Flat xyz/rpy/size — same shape MoveIt scripts expect
                kw["obstacles"] = get_service()._scene_obstacles()
            except Exception:
                pass
        # Attach viz calibration for both directions:
        #   frontend → RViz: machine → URDF (sync/plan)
        #   RViz → frontend: URDF → machine (pull_path)
        if act in ("plan", "compare", "sync", "launch", "pull_path"):
            try:
                meta = get_service()._viz_meta()
                kw["viz"] = {
                    "joint_offset_rad": list(meta.get("joint_offset_rad") or []),
                    "joint_signs": list(meta.get("joint_signs") or []),
                    "mirror_y": bool(meta.get("mirror_y", False)),
                    "joint_names": list(meta.get("joint_names") or []),
                }
            except Exception:
                pass
        return kw

    def _r8_result_payload(br: Any, result: Any) -> dict[str, Any]:
        return {
            "ok": result.ok,
            "action": result.action,
            "command": result.command,
            "returncode": result.returncode,
            "stdout": result.stdout,
            "stderr": result.stderr,
            "elapsed_s": result.elapsed_s,
            "detail": result.detail,
            "viz": (result.detail or {}).get("viz"),
            "workspace": str(br.workspace),
        }

    def _r8_run_action(action: str, body: R8ParamsBody) -> dict[str, Any]:
        from arm_planner.r8 import get_r8_bridge

        br = get_r8_bridge()
        try:
            kw = _r8_kwargs(body, action=action)
            result = br.run(action, **kw)
        except ValueError as exc:
            raise ServiceError("validation_error", str(exc), 400) from exc
        return _r8_result_payload(br, result)

    @app.get(
        "/api/r8/actions",
        tags=["r8"],
        summary="R8 可枚举动作与关节空间约定",
    )
    def r8_actions() -> dict[str, Any]:
        from arm_planner.r8 import ACTIONS, list_recipes

        return {
            "ok": True,
            "actions": list(ACTIONS),
            "endpoints": {
                "status": "GET /api/r8/status",
                "preview": "POST /api/r8/preview",
                "run": "POST /api/r8/run",
                "sync": "POST /api/r8/sync",
                "plan": "POST /api/r8/plan",
                "compare": "POST /api/r8/compare",
                "pull_path": "POST /api/r8/pull-path",
                "launch": "POST /api/r8/launch",
                "stop": "POST /api/r8/stop",
                "recipes": "GET /api/r8/recipes",
                "recipe_run": "POST /api/r8/recipes/{recipe_id}/run",
                "joint_convert": "POST /api/model/joint_convert",
                "path_fk": "POST /api/model/path_fk",
            },
            "recipes": list_recipes().get("recipes") or [],
            "joint_space": {
                "machine_to_urdf": "q_urdf = sign * (q_machine - offset)",
                "urdf_to_machine": "q_machine = sign * q_urdf + offset",
                "note": (
                    "前端/DH 用 machine；RViz/MoveIt 用 URDF。"
                    "sync/plan 推 URDF；pull_path 回 machine。"
                ),
            },
            "safe_smoke": ["status", "preview+status", "recipe:smoke"],
            "needs_ros": ["launch", "sync", "plan", "compare", "pull_path", "stop"],
        }

    @app.get("/api/r8/status", tags=["r8"], summary="R8 工作空间与 move_group 状态")
    def r8_status() -> dict[str, Any]:
        from arm_planner.r8 import get_r8_bridge

        return get_r8_bridge().status()

    @app.get(
        "/api/r8/recipes",
        tags=["r8"],
        summary="列出 MoveIt/R8 命名功能组合",
    )
    def r8_recipes() -> dict[str, Any]:
        from arm_planner.r8 import list_recipes

        return list_recipes()

    @app.get(
        "/api/r8/recipes/{recipe_id}",
        tags=["r8"],
        summary="单个 MoveIt recipe 元数据",
    )
    def r8_recipe_get(recipe_id: str) -> dict[str, Any]:
        from arm_planner.r8 import get_recipe

        meta = get_recipe(recipe_id)
        if meta is None:
            raise ServiceError("not_found", f"unknown recipe: {recipe_id}", 404)
        return {"ok": True, "recipe": meta}

    @app.post(
        "/api/r8/preview",
        tags=["r8"],
        summary="预览 R8 原始 shell 命令（不执行）",
    )
    def r8_preview(body: R8Body) -> dict[str, Any]:
        from arm_planner.r8 import get_r8_bridge

        br = get_r8_bridge()
        try:
            kw = _r8_kwargs(body, action=body.action)
            return br.preview(body.action, **kw)
        except ValueError as exc:
            raise ServiceError("validation_error", str(exc), 400) from exc

    @app.post(
        "/api/r8/run",
        tags=["r8"],
        summary="执行 R8 动作（launch/stop/plan/compare/sync/status/pull_path）",
        description=(
            "兼容入口（body.action）。推荐改用专用 REST："
            "`/api/r8/sync|plan|compare|pull-path|launch|stop`，"
            "或 `POST /api/r8/recipes/{id}/run`。"
        ),
    )
    def r8_run(body: R8Body) -> dict[str, Any]:
        return _r8_run_action(body.action, body)

    @app.post(
        "/api/r8/sync",
        tags=["r8"],
        summary="同步起点/终点/场景到 MoveIt/RViz",
    )
    def r8_sync(body: Optional[R8ParamsBody] = None) -> dict[str, Any]:
        return _r8_run_action("sync", body or R8ParamsBody())

    @app.post(
        "/api/r8/plan",
        tags=["r8"],
        summary="MoveIt/OMPL 无头规划",
    )
    def r8_plan(body: Optional[R8ParamsBody] = None) -> dict[str, Any]:
        return _r8_run_action("plan", body or R8ParamsBody())

    @app.post(
        "/api/r8/compare",
        tags=["r8"],
        summary="MoveIt 与 Arm Planner 路径对照",
    )
    def r8_compare(body: Optional[R8ParamsBody] = None) -> dict[str, Any]:
        return _r8_run_action("compare", body or R8ParamsBody())

    @app.post(
        "/api/r8/pull-path",
        tags=["r8"],
        summary="拉取 RViz/MoveIt 规划路径（URDF→machine）",
    )
    def r8_pull_path(body: Optional[R8ParamsBody] = None) -> dict[str, Any]:
        return _r8_run_action("pull_path", body or R8ParamsBody())

    @app.post(
        "/api/r8/launch",
        tags=["r8"],
        summary="启动 move_group（可选 RViz）并自动 sync",
    )
    def r8_launch(body: Optional[R8ParamsBody] = None) -> dict[str, Any]:
        return _r8_run_action("launch", body or R8ParamsBody())

    @app.post(
        "/api/r8/stop",
        tags=["r8"],
        summary="停止 move_group / RViz",
    )
    def r8_stop(body: Optional[R8ParamsBody] = None) -> dict[str, Any]:
        return _r8_run_action("stop", body or R8ParamsBody())

    @app.post(
        "/api/r8/recipes/{recipe_id}/run",
        tags=["r8"],
        summary="执行命名 MoveIt 功能组合",
        description=(
            "smoke（无 ROS）| headless_plan / sync_plan_pull（sync→plan→pull_path）"
            " | rviz_pull（仅 pull_path）"
        ),
    )
    def r8_recipe_run(
        recipe_id: str,
        body: Optional[R8RecipeRunBody] = None,
    ) -> dict[str, Any]:
        from arm_planner.r8 import get_r8_bridge, get_recipe as _get_recipe, run_recipe

        body = body or R8RecipeRunBody()
        rid = (body.recipe_id or recipe_id or "").strip()
        br = get_r8_bridge()
        # Use first recipe step as action hint for scene/viz attach; recipes
        # that need ROS will sync/plan/pull themselves.
        hint = "sync"
        meta = _get_recipe(rid)
        if meta and meta.get("steps"):
            hint = str(meta["steps"][0])
        try:
            kw = _r8_kwargs(body, action=hint)
            # For multi-step recipes also attach viz for later pull_path
            if "viz" not in kw:
                kw2 = _r8_kwargs(body, action="pull_path")
                if "viz" in kw2:
                    kw["viz"] = kw2["viz"]
            out = run_recipe(
                br,
                rid,
                kwargs=kw,
                stop_on_fail=bool(body.stop_on_fail),
            )
        except ValueError as exc:
            raise ServiceError("validation_error", str(exc), 400) from exc
        if out.get("error") == "unknown_recipe":
            raise ServiceError("not_found", f"unknown recipe: {rid}", 404)
        return out

    @app.get("/api/gplus/modules", tags=["gplus"], summary="G1–G12 模块目录")
    def gplus_modules() -> dict[str, Any]:
        from arm_planner.gplus import list_modules

        return list_modules()

    @app.get("/api/gplus/dashboard", tags=["gplus"], summary="G+ 工作台仪表盘")
    def gplus_dashboard() -> dict[str, Any]:
        from arm_planner.gplus import dashboard

        return dashboard(get_service())

    @app.get(
        "/api/gplus/modules/{module_id}",
        tags=["gplus"],
        summary="单个 G* 元数据、playbook 与交卷 schema",
    )
    def gplus_module(module_id: str) -> dict[str, Any]:
        from arm_planner.gplus import get_module
        from arm_planner.gplus.base import meta_dict

        try:
            mod = get_module(module_id)
        except KeyError as exc:
            raise ServiceError("not_found", f"unknown module: {module_id}", 404) from exc
        out: dict[str, Any] = {
            "ok": True,
            "meta": meta_dict(mod.META),
            "hw_playbook": mod.hw_playbook(),
        }
        if hasattr(mod, "materials_schema"):
            out["materials_schema"] = mod.materials_schema()
        if hasattr(mod, "catalog"):
            try:
                out["catalog"] = mod.catalog()
            except Exception:  # noqa: BLE001
                pass
        return out

    @app.post(
        "/api/gplus/modules/{module_id}/run",
        tags=["gplus"],
        summary="运行 server_service 模块（G3/G4/G6/G7/G8…）",
    )
    def gplus_run(module_id: str, body: Optional[GplusRunBody] = None) -> dict[str, Any]:
        from arm_planner.gplus import run_module

        body = body or GplusRunBody()
        try:
            return run_module(get_service(), module_id, params=body.params or {})
        except KeyError as exc:
            raise ServiceError("not_found", f"unknown module: {module_id}", 404) from exc

    @app.post(
        "/api/gplus/modules/{module_id}/analyze",
        tags=["gplus"],
        summary="客户端交卷分析（G1/G2/G5）",
    )
    def gplus_analyze(
        module_id: str, body: Optional[GplusAnalyzeBody] = None
    ) -> dict[str, Any]:
        from arm_planner.gplus import analyze_module

        body = body or GplusAnalyzeBody()
        try:
            return analyze_module(
                get_service(), module_id, materials=body.materials or {}
            )
        except KeyError as exc:
            raise ServiceError("not_found", f"unknown module: {module_id}", 404) from exc

    @app.post(
        "/api/gplus/modules/{module_id}/run-offline",
        tags=["gplus"],
        summary="[兼容] 同 /run；client_submit 模块会返回交卷指引",
        deprecated=True,
    )
    def gplus_run_offline(
        module_id: str, body: Optional[GplusRunBody] = None
    ) -> dict[str, Any]:
        return gplus_run(module_id, body)

    @app.post(
        "/api/gplus/batch-offline",
        tags=["gplus"],
        summary="批量跑 server_service 模块",
    )
    def gplus_batch_offline(body: Optional[GplusBatchBody] = None) -> dict[str, Any]:
        from arm_planner.gplus import run_all_offline

        body = body or GplusBatchBody()
        return run_all_offline(
            get_service(),
            only_offline_ready=bool(body.only_offline_ready),
            params_by_id=body.params_by_id or {},
        )

    @app.post(
        "/api/gplus/run-g17",
        tags=["gplus"],
        summary="G1–G7：仅跑 server_service；client_submit 标为待交卷",
    )
    def gplus_run_g17(body: Optional[GplusBatchBody] = None) -> dict[str, Any]:
        from arm_planner.gplus import run_server_g17

        body = body or GplusBatchBody()
        return run_server_g17(
            get_service(), params_by_id=body.params_by_id or {}
        )

    @app.post("/api/shutdown", tags=["runtime"], summary="安全关闭服务")
    def shutdown() -> dict[str, Any]:
        from arm_planner.runtime.shutdown import request_shutdown

        return request_shutdown()

    # ---- GUI pages (same process as API) ----
    @app.get("/login", include_in_schema=False)
    def login_page() -> FileResponse:
        return FileResponse(static_dir / "login.html")

    @app.get("/", include_in_schema=False)
    def gui_index() -> FileResponse:
        return FileResponse(static_dir / "index.html")

    @app.get("/render/video.html", include_in_schema=False)
    def render_video_page() -> FileResponse:
        return FileResponse(static_dir / "render" / "video.html")

    # Static assets only — do NOT mount at "/" or Swagger (/docs) gets swallowed.
    if static_dir.is_dir():
        for name in ("css", "js", "icons", "vendor", "render"):
            folder = static_dir / name
            if folder.is_dir():
                app.mount(f"/{name}", StaticFiles(directory=str(folder)), name=name)

    from arm_planner.paths_models import models_mount_dir

    models_root = models_mount_dir()
    if models_root is not None:
        app.mount("/models", StaticFiles(directory=str(models_root)), name="models")

    def custom_openapi() -> dict[str, Any]:
        if app.openapi_schema:
            return app.openapi_schema
        schema = get_openapi(
            title=app.title,
            version=app.version,
            description=app.description,
            routes=app.routes,
            tags=OPENAPI_TAGS,
        )
        schema["info"]["x-gui"] = "/"
        schema["info"]["x-docs"] = "/docs"
        app.openapi_schema = schema
        return app.openapi_schema

    app.openapi = custom_openapi  # type: ignore[method-assign]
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
        from arm_planner.paths import read_last_profile_id

        ex = examples_dir()
        try:
            from arm_planner.runtime.profiles import builtin_bundle_paths

            last = read_last_profile_id() or "elite_ec616"
            try:
                robot_y, scene_y, plan_y = builtin_bundle_paths(last)
            except KeyError:
                last = "elite_ec616"
                robot_y, scene_y, plan_y = builtin_bundle_paths(last)
            svc.load_examples_bundle(
                robot_y, scene_y, plan_y, profile_id=last
            )
        except Exception:
            pass
    app = create_app(svc)
    print(f"[arm-planner] GUI     http://{host}:{port}/")
    print(f"[arm-planner] Swagger http://{host}:{port}/docs")
    uvicorn.run(app, host=host, port=port, log_level="info")
