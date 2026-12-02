"""G2 — 安全故障注入：服务端提供剧本；客户端注入采证后交卷分析。"""

from __future__ import annotations

from typing import Any, Optional

from arm_planner.gplus.base import MODE_CLIENT, GMeta, GResult

META = GMeta(
    id="G2",
    title="安全故障注入剧本",
    gap_ref="§3.4",
    roi="high",
    mode=MODE_CLIENT,
    owner="client",
    summary="服务端只提供剧本目录与交卷对照分析；注入与采证必须在 Client。",
    missing=["与真机使能/故障位的实读实写", "PLC 安全回路", "看门狗/重连实注入"],
    ui_hint="Client 按 scenario 注入 → POST G2/analyze 提交 observed_states",
)

# Keep in sync with arm_client.g2_scenarios.SCENARIOS (demo flags / expect tokens).
SCENARIOS = [
    {
        "id": "tracking_overdev",
        "label": "跟踪超差",
        "inject": "dry_run 实测偏置 + 收紧 e_max → TRACKING_LAG",
        "expect": ["TRACKING_LAG", "FAULT", "log:overdev"],
        "demo": True,
    },
    {
        "id": "max_delta_trip",
        "label": "单步超限 MAX_DELTA",
        "inject": "篡改中段 tt_add_joint |Δq|",
        "expect": ["MAX_DELTA", "FAULT", "log:max_delta"],
        "demo": True,
    },
    {
        "id": "soft_limit_trip",
        "label": "软限位越界",
        "inject": "首点关节越软限位",
        "expect": ["SOFT_LIMIT", "FAULT", "log:soft_limit"],
        "demo": True,
    },
    {
        "id": "soft_estop",
        "label": "软件急停注入",
        "inject": "墙钟到达后 soft estop",
        "expect": ["ESTOP", "FAULT", "log:estop"],
        "demo": True,
    },
    {
        "id": "enable_denied",
        "label": "未使能却下发",
        "inject": "去掉 arm/tt_init 后直接写流",
        "expect": ["NOT_ARMED", "REJECT", "no_motion"],
        "demo": True,
    },
    {
        "id": "watchdog_timeout",
        "label": "看门狗超时（待接）",
        "inject": "停止 telemetry 心跳 > threshold",
        "expect": ["FAULT", "disarm", "log:watchdog"],
        "demo": False,
    },
    {
        "id": "reconnect_timeout",
        "label": "链路超时重连失败（待接）",
        "inject": "断开 monitor 超过 reconnect_budget",
        "expect": ["FAULT", "session_abort"],
        "demo": False,
    },
]


def materials_schema() -> dict[str, Any]:
    return {
        "module_id": "G2",
        "required": ["scenario_id", "observed_states"],
        "fields": {
            "scenario_id": {"type": "string", "enum": [s["id"] for s in SCENARIOS]},
            "observed_states": {
                "type": "array",
                "desc": "Client 注入后观察到的状态序列，如 [IDLE, STREAMING, TRACKING_LAG, FAULT]",
            },
            "log_events": {
                "type": "array",
                "desc": "可选日志事件 id/文本列表（匹配 expect 里 log:xxx）",
            },
            "dry_run": {"type": "boolean", "default": True},
            "stop_reason": {"type": "string", "desc": "Client pull stop_reason（辅助）"},
        },
        "catalog": SCENARIOS,
        "demo_ids": [s["id"] for s in SCENARIOS if s.get("demo")],
    }


def catalog() -> dict[str, Any]:
    demo = [s for s in SCENARIOS if s.get("demo")]
    return {
        "ok": True,
        "module_id": "G2",
        "scenarios": SCENARIOS,
        "n": len(SCENARIOS),
        "n_demo": len(demo),
        "demo_ids": [s["id"] for s in demo],
        "ui_blurb": (
            f"剧本目录 {len(SCENARIOS)} 条（可演示 {len(demo)}）；"
            "注入与采证在 Client，交卷后服务端对照 expect。"
        ),
    }


def analyze(svc: Any, *, materials: Optional[dict[str, Any]] = None) -> GResult:
    _ = svc
    materials = materials or {}
    sid = str(materials.get("scenario_id") or "").strip()
    sc = next((s for s in SCENARIOS if s["id"] == sid), None)
    if not sc:
        return GResult(
            ok=False,
            module_id="G2",
            mode=MODE_CLIENT,
            title=META.title,
            error="缺少或未知 scenario_id；先 GET 模块或 materials_schema.catalog",
            report={"materials_schema": materials_schema(), "catalog": catalog()},
        )

    observed = materials.get("observed_states") or []
    if not isinstance(observed, list) or not observed:
        return GResult(
            ok=False,
            module_id="G2",
            mode=MODE_CLIENT,
            title=META.title,
            error="缺少 materials.observed_states：Client 注入采证后再交卷",
            report={"scenario": sc, "materials_schema": materials_schema()},
        )

    expect = list(sc.get("expect") or [])
    obs_norm = [str(x).upper() for x in observed]
    expect_hit = []
    for e in expect:
        token = str(e).split(":")[-1].upper() if ":" in str(e) else str(e).upper()
        hit = any(token in o or o == token for o in obs_norm)
        hit = hit or any(str(e).upper() in o or o == str(e).upper() for o in obs_norm)
        expect_hit.append({"expect": e, "hit": hit})

    logs = materials.get("log_events") or []
    log_ok = True
    for e in expect:
        if str(e).startswith("log:"):
            needle = str(e).split(":", 1)[1].lower()
            log_ok = log_ok and any(needle in str(x).lower() for x in logs)

    n_hit = sum(1 for x in expect_hit if x["hit"])
    # Primary: first expect state should appear
    primary_ok = bool(expect_hit and expect_hit[0]["hit"])
    ok = primary_ok and (log_ok if any(str(e).startswith("log:") for e in expect) else True)

    report = {
        "scenario": sc,
        "observed_states": observed,
        "log_events": logs,
        "expect_hit": expect_hit,
        "n_expect": len(expect),
        "n_hit": n_hit,
        "stop_reason": materials.get("stop_reason"),
        "dry_run": bool(materials.get("dry_run", True)),
        "ui_blurb": (
            f"G2 {sid}：命中 {n_hit}/{len(expect)}；"
            + ("对照通过。" if ok else "未命中主期望状态，检查 Client 注入与日志。")
        ),
    }
    try:
        store = getattr(svc, "gplus_last_analyze", None) or {}
        store["G2"] = report
        svc.gplus_last_analyze = store
    except Exception:  # noqa: BLE001
        pass

    return GResult(
        ok=ok,
        module_id="G2",
        mode=MODE_CLIENT,
        title=META.title,
        report=report,
        artifacts=[{"kind": "fault_inject_result", "scenario_id": sid}],
        next_hw_steps=[
            "未通过则核对 R2 状态机与注入参数",
            "真机注入须二次确认",
        ],
        error=None if ok else "注入结果未满足剧本期望",
    )


def run(svc: Any, *, params: Optional[dict[str, Any]] = None) -> GResult:
    """Only return catalog — do not pretend inject ran."""
    _ = (svc, params)
    cat = catalog()
    return GResult(
        ok=False,
        module_id="G2",
        mode=MODE_CLIENT,
        title=META.title,
        error=(
            "G2 为 client_submit：服务端只提供剧本。"
            "Client 注入采证后 POST /api/gplus/modules/G2/analyze"
        ),
        report={**cat, "materials_schema": materials_schema()},
        next_hw_steps=["Client 选 scenario → 注入 → analyze 交卷"],
    )


def run_offline(svc: Any, *, params: Optional[dict[str, Any]] = None) -> GResult:
    return run(svc, params=params)


def hw_playbook() -> dict[str, Any]:
    return {
        "module_id": "G2",
        "steps": [
            {"ui": "拉取剧本目录", "api": "GET /api/gplus/modules/G2"},
            {
                "ui": "Client 跑注入",
                "api": "POST /api/ec616/g2/run-scenario",
                "note": "默认 dry_run；可演示 id 见 demo_ids",
            },
            {
                "ui": "交卷对照",
                "api": "POST /api/gplus/modules/G2/analyze",
                "body": "scenario_id + observed_states + log_events",
            },
        ],
        "scenarios": [s["id"] for s in SCENARIOS],
        "demo_ids": [s["id"] for s in SCENARIOS if s.get("demo")],
        "materials_schema": materials_schema(),
    }
