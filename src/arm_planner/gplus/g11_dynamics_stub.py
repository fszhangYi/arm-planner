"""G11 — 动力学 / 力控占位。"""

from __future__ import annotations

from typing import Any, Optional

from arm_planner.gplus.base import GMeta, GResult

META = GMeta(
    id="G11",
    title="动力学与力控（占位）",
    gap_ref="§3.5",
    roi="low",
    mode="deferred",
    summary="对应原 R7/R10；无辨识与工艺包时不开发。",
    missing=["惯性辨识", "力传感器产品假设", "柔顺控制"],
    ui_hint="G+ → G11",
)


def run_offline(svc: Any, *, params: Optional[dict[str, Any]] = None) -> GResult:
    return GResult(
        ok=True,
        module_id="G11",
        mode="deferred",
        title=META.title,
        report={"ref": ["R7", "R10"], "status": "wont_schedule_in_gplus"},
        warnings=["明确低 ROI，仅模块占位保持地图完整"],
    )


def hw_playbook() -> dict[str, Any]:
    return {"module_id": "G11", "deferred": True}
