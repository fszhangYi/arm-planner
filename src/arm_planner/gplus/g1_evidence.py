"""G1 — 真机短闭环证据包：客户端交卷，服务端只分析。"""

from __future__ import annotations

import time
from typing import Any, Optional

from arm_planner.gplus.base import MODE_CLIENT, GMeta, GResult
from arm_planner.gplus.teach import teach_book

META = GMeta(
    id="G1",
    title="真机短闭环证据包",
    gap_ref="§3.4",
    roi="highest",
    mode=MODE_CLIENT,
    owner="client",
    summary="客户端提交名义轨迹 + 实测；服务端分析跟踪误差并打成证据报告。",
    missing=[
        "可对外复现的短录像绑定同一 run_id",
        "长期节拍统计入库",
    ],
    ui_hint="Client 配方：plan → export → pull-run → POST G1/analyze",
)


def materials_schema() -> dict[str, Any]:
    return {
        "module_id": "G1",
        "required": ["measured", "nominal_or_commands"],
        "fields": {
            "measured": {
                "type": "array",
                "desc": "实测帧列表，至少含 t + q_rad（Client 执行采数）",
            },
            "nominal": {
                "type": "array",
                "desc": "名义轨迹帧；可与 commands 二选一",
            },
            "commands": {
                "type": "array",
                "desc": "导出契约命令；可从 tt_add_joint 派生 nominal",
            },
            "adapter_id": {"type": "string", "default": "ec616_tt"},
            "plan": {"type": "object", "desc": "可选规划摘要"},
            "stop_reason": {"type": "string"},
            "e_max_deg": {"type": "number", "default": 8.0},
            "lag_max_s": {"type": "number", "default": 0.35},
            "fault_debounce": {"type": "integer", "default": 8},
            "media": {"type": "object", "desc": "可选录像绑定"},
        },
        "forbidden": "服务端不得伪造 measured；无交卷材料则拒绝分析",
    }


def _nominal_from_commands(commands: list[Any]) -> list[dict[str, Any]]:
    nominal: list[dict[str, Any]] = []
    for c in commands or []:
        if not isinstance(c, dict):
            continue
        if str(c.get("op") or "") != "tt_add_joint":
            continue
        q = c.get("joints_rad")
        if q is None:
            continue
        nominal.append(
            {
                "t": c.get("t") or 0.0,
                "q_rad": q,
                "op": "tt_add_joint",
                "i": c.get("i"),
            }
        )
    return nominal


def analyze(svc: Any, *, materials: Optional[dict[str, Any]] = None) -> GResult:
    materials = materials or {}
    measured = materials.get("measured")
    if not isinstance(measured, list) or not measured:
        return GResult(
            ok=False,
            module_id="G1",
            mode=MODE_CLIENT,
            title=META.title,
            error="缺少 materials.measured：请由 Client 执行后交卷，服务端不伪造实测",
            next_hw_steps=[
                "Client：规划 → 导出 → pull-run（dry_run 可演示）",
                "POST /api/gplus/modules/G1/analyze 提交 measured + nominal",
            ],
            report={"materials_schema": materials_schema()},
        )

    nominal = materials.get("nominal")
    if not isinstance(nominal, list) or not nominal:
        commands = materials.get("commands")
        if isinstance(commands, list) and commands:
            nominal = _nominal_from_commands(commands)
    if not isinstance(nominal, list) or not nominal:
        return GResult(
            ok=False,
            module_id="G1",
            mode=MODE_CLIENT,
            title=META.title,
            error="缺少 materials.nominal（或可由 commands 派生）：Client 须提交规划/导出名义轨迹",
            report={"materials_schema": materials_schema()},
        )

    adapter_id = str(materials.get("adapter_id") or "ec616_tt")
    # Align with live pull defaults (3° is too tight for EC616 + 8ms TT).
    thresholds = {
        "e_max_deg": materials.get("e_max_deg", 8.0),
        "lag_max_s": materials.get("lag_max_s", 0.2),
        "fault_debounce": materials.get("fault_debounce", 8),
    }
    run_id = str(materials.get("run_id") or f"g1_{int(time.time())}")

    try:
        tracking = svc.analyze_execution_session(
            measured=list(measured),
            nominal=list(nominal),
            adapter_id=adapter_id,
            thresholds=thresholds,
            stop_reason=materials.get("stop_reason"),
            meta={"gplus": "G1", "run_id": run_id, **(materials.get("meta") or {})},
        )
    except Exception as exc:  # noqa: BLE001
        return GResult(
            ok=False,
            module_id="G1",
            mode=MODE_CLIENT,
            title=META.title,
            error=f"分析失败：{exc}",
        )

    rep = tracking.get("report") if isinstance(tracking, dict) else None
    rep = rep if isinstance(rep, dict) else {}
    ok = bool(tracking.get("ok", True))
    if "ok" in rep:
        ok = bool(rep.get("ok"))

    pack = {
        "run_id": run_id,
        "profile_id": getattr(svc, "current_profile_id", None),
        "created_at": time.strftime("%Y-%m-%dT%H:%M:%S"),
        "mode": "client_submit_analyze",
        "plan": materials.get("plan"),
        "n_nominal": tracking.get("n_nominal"),
        "n_measured": tracking.get("n_measured"),
        "adapter_id": adapter_id,
        "tracking": rep,
        "media": materials.get("media"),
        "measured_source": "client_submitted",
        "ui_blurb": (
            f"证据报告 {run_id}：Client 已交卷 measured={tracking.get('n_measured')} / "
            f"nominal={tracking.get('n_nominal')}；"
            + ("跟踪分析通过。" if ok else "跟踪分析未通过，见 tracking。")
        ),
    }
    try:
        store = getattr(svc, "gplus_last_analyze", None) or {}
        store["G1"] = pack
        svc.gplus_last_analyze = store
    except Exception:  # noqa: BLE001
        pass

    err = None
    if not ok:
        bits = [
            f"stop={rep.get('stop_reason') or pack.get('stop_reason') or '?'}",
            f"peak_e={rep.get('peak_e_q_max_deg')}°",
            f"e_max={(rep.get('thresholds') or {}).get('e_max_deg')}°",
            f"max_lag={rep.get('max_lag_s')}s",
            f"n_meas={tracking.get('n_measured')}",
            f"n_nom={tracking.get('n_nominal')}",
        ]
        if rep.get("fault"):
            bits.insert(1, f"fault={rep.get('fault')}")
        err = "跟踪分析未通过：" + " · ".join(str(x) for x in bits if x is not None)

    return GResult(
        ok=ok,
        module_id="G1",
        mode=MODE_CLIENT,
        title=META.title,
        report=pack,
        artifacts=[{"kind": "evidence_pack", "run_id": run_id, "body": pack}],
        next_hw_steps=[
            "真机：dry_run=false 再交卷对比",
            "可选绑定录像到 media",
        ],
        warnings=[],
        error=err,
    )


def run(svc: Any, *, params: Optional[dict[str, Any]] = None) -> GResult:
    """G1 禁止服务端自跑；必须走 analyze。"""
    _ = (svc, params)
    return GResult(
        ok=False,
        module_id="G1",
        mode=MODE_CLIENT,
        title=META.title,
        error=(
            "G1 为 client_submit：服务端不伪造 measured。"
            "请 Client 备料后 POST /api/gplus/modules/G1/analyze"
        ),
        report={"materials_schema": materials_schema()},
        next_hw_steps=[
            "Client 配方 ec616_gplus_g1：plan → export → pull-run → analyze"
        ],
    )


# Back-compat alias (will fail with guidance)
def run_offline(svc: Any, *, params: Optional[dict[str, Any]] = None) -> GResult:
    return run(svc, params=params)


def hw_playbook() -> dict[str, Any]:
    steps = [
        {"ui": "Planner/API 规划并导出", "api": "POST /api/plan/run + POST /api/execution/export"},
        {"ui": "Client 执行采数（默认 dry_run）", "api": "Client pull-run / ec616 执行"},
        {
            "ui": "交卷分析",
            "api": "POST /api/gplus/modules/G1/analyze",
            "note": "body: measured + nominal|commands",
        },
    ]
    return teach_book(
        module_id="G1",
        client_recipe="ec616_gplus_g1",
        steps=steps,
        teach_steps=[
            {
                "title": "Planner 规划并导出契约",
                "body": "顶栏加载 elite_ec616 → 中栏确认起终点 → 点「规划」→ 执行页导出轨迹 JSON。",
                "api": "POST /api/plan/run → POST /api/execution/export",
                "expect": "规划 ok=true；导出含 last trajectory / run_id",
                "ui": "中栏「规划」+ 画布旁「执行」→ 导出",
            },
            {
                "title": "Client 拉取并执行采数",
                "body": "Client 选配方 ec616_gplus_g1：连 Planner → pull-run；真机须急停旁，演示可 dry_run。",
                "api": "Client recipe ec616_gplus_g1",
                "expect": "Client 侧 measured 就绪（dry_run 亦须标明来源）",
                "ui": "arm-client 配方「G1 交卷分析」",
            },
            {
                "title": "交卷 G1 分析",
                "body": "把 measured 与名义轨迹一并 POST；服务端只做分析，不伪造采数。",
                "api": "POST /api/gplus/modules/G1/analyze",
                "expect": "报告含跟踪误差、measured_source=client_submitted",
                "ui": "G+ 卡 G1 →「怎么做」看 schema；交卷在 Client",
            },
        ],
        title=META.title,
        prereq=["elite_ec616", "Client 连 Planner", "可导出轨迹"],
        safety="真机步必须人在急停旁；演示可用 dry_run 交卷。",
        materials_schema=materials_schema(),
    )
