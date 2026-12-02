"""G8 — R8/MoveIt 深化（离线：契约与同题对比骨架；真规划需 Linux ROS）。"""

from __future__ import annotations

from typing import Any, Optional

from arm_planner.gplus.base import MODE_SERVER, GMeta, GResult
from arm_planner.gplus.teach import teach_book

META = GMeta(
    id="G8",
    title="R8 同题对比骨架",
    gap_ref="§3.1",
    roi="mid_low",
    mode=MODE_SERVER,
    owner="server",
    summary="离线检查 R8 actions/recipes/status；生成与本地规划并排的 KPI 表头。真 plan 需 ROS。",
    missing=["OMPL 同场景成功/时间/质量并表", "失败诊断透传产品化"],
    ui_hint="G+ → G8；有 ROS 时跳转 MoveIt 面板",
)


def run(svc: Any, *, params: Optional[dict[str, Any]] = None) -> GResult:
    warnings: list[str] = []
    status = None
    try:
        from arm_planner.r8.bridge import R8Bridge
        from arm_planner.r8.recipes import list_recipes

        bridge = R8Bridge()
        status = bridge.run("status").detail if hasattr(bridge, "run") else None
        recipes = list_recipes()
    except Exception as exc:  # noqa: BLE001
        warnings.append(f"r8 import/status: {exc}")
        recipes = {"recipes": [], "error": str(exc)}

    kpi_skeleton = {
        "columns": [
            "scene_id",
            "pose_pair_id",
            "stack",
            "ok",
            "time_s",
            "n_waypoints",
            "path_length",
        ],
        "rows_example": [
            {
                "scene_id": "dual_wall",
                "pose_pair_id": "r5_demo",
                "stack": "local_bi_rrt",
                "ok": None,
                "time_s": None,
                "n_waypoints": None,
                "path_length": None,
            },
            {
                "scene_id": "dual_wall",
                "pose_pair_id": "r5_demo",
                "stack": "moveit_ompl",
                "ok": None,
                "time_s": None,
                "n_waypoints": None,
                "path_length": None,
            },
        ],
        "note": "离线只提供表头；Linux 上填 moveit 行，本机填 local 行",
    }
    return GResult(
        ok=True,
        module_id="G8",
        mode=MODE_SERVER,
        title=META.title,
        report={"r8_status": status, "recipes": recipes, "kpi_skeleton": kpi_skeleton},
        artifacts=[{"kind": "r8_kpi_skeleton", "body": kpi_skeleton}],
        next_hw_steps=[
            "Linux：recipes/headless_plan 后填 KPI 行",
            "与 G4 同一 scene/pose 对齐",
        ],
        warnings=warnings + (["无 ROS 时不可真规划"] if not status else []),
    )


def hw_playbook() -> dict[str, Any]:
    steps = [
        {"ui": "G8 离线骨架", "api": "POST /api/gplus/modules/G8/run"},
        {"ui": "MoveIt 面板 sync→plan→pull", "api": "/api/r8/sync|plan|pull-path"},
    ]
    return teach_book(
        module_id="G8",
        client_recipe="ec616_gplus_g8",
        steps=steps,
        teach_steps=[
            {
                "title": "Planner 跑 G8 离线骨架",
                "body": "Windows 本机可跑契约骨架；真 KPI 需 Linux ROS。",
                "api": "POST /api/gplus/modules/G8/run",
                "expect": "报告含 assumed_apis / blocked_reason",
                "ui": "G+ → G8「怎么做」",
            },
            {
                "title": "R8 MoveIt 同题对照",
                "body": "中栏展开 R8：sync 场景 → 无头 plan 或 RViz 拉回紫线。",
                "api": "/api/r8/sync → /api/r8/plan → /api/r8/pull-path",
                "expect": "有 ROS 时 pull-path 叠画；无则看 API 错误指引",
                "ui": "R8 面板 / 示教 r8_moveit",
            },
        ],
        needs_ros=True,
    )


def run_offline(svc: Any, *, params: Optional[dict[str, Any]] = None) -> GResult:
    return run(svc, params=params)
