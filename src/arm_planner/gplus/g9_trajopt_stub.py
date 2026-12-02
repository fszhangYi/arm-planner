"""G9 — 真轨迹优化（TOPP 等）占位模块。"""

from __future__ import annotations

from typing import Any, Optional

from arm_planner.gplus.base import GMeta, GResult

META = GMeta(
    id="G9",
    title="真轨迹优化（专项占位）",
    gap_ref="§3.2",
    roi="mid_low",
    mode="deferred",
    summary="登记 TOPP/力矩约束专项边界；离线仅输出需求卡，不实现求解器。",
    missing=["TOPP 求解器", "力矩/功率约束模型", "与赋时流水线切换开关"],
    ui_hint="G+ → G9 需求卡；勿与「② 赋时」混淆",
)


def run_offline(svc: Any, *, params: Optional[dict[str, Any]] = None) -> GResult:
    card = {
        "proposal": "time_optimal_path_parameterization",
        "inputs": ["collision_free_path", "v_max", "a_max", "optional torque limits"],
        "non_goals": ["do_not_rename_scurve_timing_as_trajopt"],
        "exit_criteria": ["same path geometry", "shorter or equal duration", "limits respected"],
    }
    return GResult(
        ok=True,
        module_id="G9",
        mode="deferred",
        title=META.title,
        report=card,
        artifacts=[{"kind": "research_card", "body": card}],
        next_hw_steps=["单独立项后再接 UI 切换"],
        warnings=["本迭代不实现求解"],
    )


def hw_playbook() -> dict[str, Any]:
    return {"module_id": "G9", "deferred": True, "steps": []}
