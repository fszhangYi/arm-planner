"""G12 — 产线功能安全认证占位。"""

from __future__ import annotations

from typing import Any, Optional

from arm_planner.gplus.base import GMeta, GResult
from arm_planner.gplus.teach import teach_book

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
    steps = [
        {"ui": "占位：SIL/PL 认证", "note": "体系工程，非本仓迭代"},
        {"ui": "软件代理", "note": "日常安全剧本用 G2"},
    ]
    return teach_book(
        module_id="G12",
        client_recipe=None,
        steps=steps,
        teach_steps=[
            {
                "title": "功能安全不在本仓交付",
                "body": "SIL/PL 与 PLC 安全一体属外部认证项目；G12 只保留说明。",
                "expect": "status=external_program",
                "ui": "G+ → G12「怎么做」",
            },
            {
                "title": "软件侧继续用 G2",
                "body": "注入/停因剧本走 G2 client_submit；勿把 G12 当可跑服务。",
                "expect": "report.software_proxy=G2",
                "ui": "G+ G2 + Client ec616_gplus_g2",
            },
        ],
        deferred=True,
    )
