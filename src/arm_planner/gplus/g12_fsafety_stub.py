"""G12 — 产线功能安全认证占位。"""

from __future__ import annotations

from typing import Any, Optional

from arm_planner.gplus.base import GMeta, GResult

META = GMeta(
    id="G12",
    title="功能安全认证（占位）",
    gap_ref="§3.4 / §3.6",
    roi="lowest",
    mode="deferred",
    summary="SIL/PL 与 PLC 安全一体属体系工程；本仓只保留边界说明。",
    missing=["安全 PLC 接口", "第三方认证", "安全功能需求规格"],
    ui_hint="G+ → G12；软件侧继续用 G2",
)


def run_offline(svc: Any, *, params: Optional[dict[str, Any]] = None) -> GResult:
    return GResult(
        ok=True,
        module_id="G12",
        mode="deferred",
        title=META.title,
        report={"ref": "R11", "software_proxy": "G2", "status": "external_program"},
        next_hw_steps=["另立项，不走日常功能迭代"],
    )


def hw_playbook() -> dict[str, Any]:
    return {"module_id": "G12", "deferred": True}
