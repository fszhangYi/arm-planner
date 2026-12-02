"""G7 — 接近/撤离多段模板（离线：由起终点生成段）。"""

from __future__ import annotations

from typing import Any, Optional

import numpy as np

from arm_planner.gplus.base import MODE_SERVER, GMeta, GResult

META = GMeta(
    id="G7",
    title="接近/撤离段模板",
    gap_ref="§3.5",
    roi="mid",
    mode=MODE_SERVER,
    owner="server",
    summary="在关节空间生成 approach → process → retreat 三段路点模板，写入契约版本。",
    missing=["笛卡尔直线接近", "与 MES 夹具号联动"],
    ui_hint="G+ → G7；生成后可「写入起终点为 process 段」",
)


def _as_q(x: Any) -> Optional[np.ndarray]:
    if x is None:
        return None
    try:
        a = np.asarray(x, dtype=float).reshape(-1)
        return a if a.size >= 6 else None
    except Exception:  # noqa: BLE001
        return None


def run(svc: Any, *, params: Optional[dict[str, Any]] = None) -> GResult:
    params = params or {}
    start = _as_q(params.get("start_q"))
    goal = _as_q(params.get("goal_q"))
    if start is None or goal is None:
        # try service teach / last
        start = start or _as_q(getattr(svc, "r5_demo_start_q", None))
        goal = goal or _as_q(getattr(svc, "r5_demo_goal_q", None))
    if start is None or goal is None:
        return GResult(
            ok=False,
            module_id="G7",
            mode=MODE_SERVER,
            title=META.title,
            error="需要 start_q / goal_q（或已有 R5 演示起终点）",
        )

    alpha = float(params.get("approach_blend", 0.15))
    alpha = min(max(alpha, 0.05), 0.45)
    approach = start + alpha * (goal - start)
    retreat = goal + alpha * (start - goal)
    # Keep within a crude box toward start/goal
    segments = {
        "version": "g7.segment.v1",
        "approach": {"q": approach.tolist(), "role": "approach"},
        "process_start": {"q": start.tolist(), "role": "process_start"},
        "process_goal": {"q": goal.tolist(), "role": "process_goal"},
        "retreat": {"q": retreat.tolist(), "role": "retreat"},
        "sequence": ["approach", "process_start", "process_goal", "retreat"],
        "apply_to_form": {
            "start_q": approach.tolist(),
            "goal_q": retreat.tolist(),
            "note": "前端可一键写入：起点=接近点，终点=撤离点（演示用）",
        },
        "ui_blurb": (
            f"已生成 4 段模板（blend={alpha:.2f}）。"
            "示教中会演示「应用到起终点」：用接近点→撤离点替换表单。"
        ),
        "note": "关节空间线性插值模板；接臂前仍需对各段做规划/碰撞检查",
    }
    return GResult(
        ok=True,
        module_id="G7",
        mode=MODE_SERVER,
        title=META.title,
        report=segments,
        artifacts=[{"kind": "segment_template", "body": segments}],
        next_hw_steps=[
            "对 sequence 各段分别规划并合并契约",
            "真机先 dry_run 整段",
        ],
    )


def hw_playbook() -> dict[str, Any]:
    return {
        "module_id": "G7",
        "steps": [
            {"ui": "填起终点 → G7 生成模板", "api": "run-offline"},
            {"ui": "分段规划 / 合并导出", "note": "Client 可后续接多段 recipe"},
        ],
    }


def run_offline(svc: Any, *, params: Optional[dict[str, Any]] = None) -> GResult:
    return run(svc, params=params)
