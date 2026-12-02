"""G10 — 在线场景 / 点云占位。"""

from __future__ import annotations

from typing import Any, Optional

from arm_planner.gplus.base import GMeta, GResult
from arm_planner.gplus.teach import teach_book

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
    steps = [
        {"ui": "占位：在线场景 API 假设", "note": "无传感器时不实现"},
        {"ui": "与静态 catalog 共存策略", "note": "待专项"},
    ]
    return teach_book(
        module_id="G10",
        client_recipe=None,
        steps=steps,
        teach_steps=[
            {
                "title": "诚实边界：仅占位",
                "body": "无深度相机/点云管线时不开发 octomap；G+ 卡仅说明 assumed API。",
                "expect": "run 返回 blocked_reason=no_sensor_pipeline",
                "ui": "G+ → G10「怎么做」",
            },
            {
                "title": "未来接入点",
                "body": "假设 POST scene/online/update；与 G4 静态 catalog 策略另案。",
                "api": "POST /api/scene/online/update（未实现）",
                "expect": "传感器合同就绪后再立项",
                "ui": "—",
            },
        ],
        deferred=True,
    )
