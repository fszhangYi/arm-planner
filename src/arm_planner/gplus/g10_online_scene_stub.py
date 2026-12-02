"""G10 — 在线场景 / 点云占位。"""

from __future__ import annotations

from typing import Any, Optional

from arm_planner.gplus.base import GMeta, GResult

META = GMeta(
    id="G10",
    title="在线场景（占位）",
    gap_ref="§3.3",
    roi="low_mid",
    mode="deferred",
    summary="无感知管线时不实现 octomap；离线记录接口假设。",
    missing=["深度相机/点云管线", "时变障碍更新", "与 catalog 静态场景共存策略"],
    ui_hint="G+ → G10；有传感器合同再启用",
)


def run_offline(svc: Any, *, params: Optional[dict[str, Any]] = None) -> GResult:
    card = {
        "assumed_apis": ["POST /api/scene/online/update", "GET /api/scene/online/status"],
        "data": ["PointCloud2 or occupancy grid"],
        "blocked_reason": "no_sensor_pipeline",
    }
    return GResult(
        ok=True,
        module_id="G10",
        mode="deferred",
        title=META.title,
        report=card,
        next_hw_steps=["传感器就绪后开专项"],
        warnings=["离线仅占位"],
    )


def hw_playbook() -> dict[str, Any]:
    return {"module_id": "G10", "deferred": True}
