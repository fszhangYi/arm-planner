"""G11 — 动力学 / 力控占位。"""

from __future__ import annotations

from typing import Any, Optional

from arm_planner.gplus.base import GMeta, GResult
from arm_planner.gplus.teach import teach_book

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
    steps = [
        {"ui": "占位：动力学/力控", "note": "对应 R7/R10"},
        {"ui": "Client 配方（预留）", "note": "ec616_gplus_g11"},
    ]
    return teach_book(
        module_id="G11",
        client_recipe="ec616_gplus_g11",
        steps=steps,
        teach_steps=[
            {
                "title": "模块地图完整性",
                "body": "无辨识与力传感器产品假设时不排期；G+ 仅保留边界卡。",
                "expect": "run 返回 wont_schedule_in_gplus",
                "ui": "G+ → G11",
            },
            {
                "title": "软件侧替代路径",
                "body": "柔顺/力控需求先落在工艺包与 R7；日常验收不依赖 G11。",
                "expect": "报告 ref R7/R10",
                "ui": "差距文档 §3.5",
            },
        ],
        deferred=True,
    )
