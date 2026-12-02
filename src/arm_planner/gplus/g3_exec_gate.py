"""G3 — 可执行性默认门禁（离线对最近轨迹跑检查并给出 gate 决策）。"""

from __future__ import annotations

from typing import Any, Optional

from arm_planner.gplus.base import MODE_SERVER, GMeta, GResult
from arm_planner.gplus.teach import teach_book

META = GMeta(
    id="G3",
    title="可执行性门禁",
    gap_ref="§3.2",
    roi="high",
    mode=MODE_SERVER,
    owner="server",
    summary="对服务端已有时间轨迹跑 R3 检查；产出 PASS/REJECT 与故障分类（纯服务）。",
    missing=["导出/下发路径默认强制拒绝未通过项", "与产线节拍数字绑定"],
    ui_hint="Client/Planner 规划成功后 POST G3/run",
)


def _lim_param(params: dict[str, Any], key: str) -> Any:
    if key not in params or params.get(key) is None:
        return None
    return params.get(key)


def run(svc: Any, *, params: Optional[dict[str, Any]] = None) -> GResult:
    params = params or {}
    require = bool(params.get("require_executable", True))
    include_tt = bool(params.get("include_tt", True))
    report: dict[str, Any] = {
        "require_executable": require,
        "include_tt": include_tt,
        "semantics": "gate_pass_or_reject",
    }
    warnings: list[str] = []

    if getattr(svc, "last_trajectory", None) is None:
        return GResult(
            ok=False,
            module_id="G3",
            mode=MODE_SERVER,
            title=META.title,
            report=report,
            error="无最近时间轨迹：请先规划成功并生成赋时轨迹",
            next_hw_steps=["规划 → 再跑 G3"],
        )

    check_kwargs: dict[str, Any] = {
        "store": True,
        "triggered_by": "g3_gplus",
        "include_tt": include_tt,
        "adapter_id": params.get("adapter_id") or "ec616_tt",
        # Soft default: jerk warn-only unless caller forces strict_jerk.
        "strict_jerk": bool(params.get("strict_jerk"))
        if params.get("strict_jerk") is not None
        else False,
    }
    for key in (
        "v_lim",
        "a_lim",
        "j_lim",
        "tol_frac",
        "tt_t",
        "max_delta_deg",
        "stream_max_rad_s",
    ):
        val = _lim_param(params, key)
        if val is not None:
            check_kwargs[key] = val
    report["check_params"] = {
        k: check_kwargs[k]
        for k in check_kwargs
        if k not in {"store", "triggered_by"}
    }

    exe = None
    try:
        if hasattr(svc, "check_trajectory_executability"):
            exe = svc.check_trajectory_executability(**check_kwargs)
        elif getattr(svc, "last_executability", None) is not None:
            exe = dict(svc.last_executability)
            warnings.append("使用缓存 last_executability")
    except Exception as exc:  # noqa: BLE001
        return GResult(
            ok=False,
            module_id="G3",
            mode=MODE_SERVER,
            title=META.title,
            report=report,
            error=f"无法检查可执行性：{exc}",
            next_hw_steps=["确认轨迹已生成"],
        )

    ok_flag = True
    faults: list[Any] = []
    if isinstance(exe, dict):
        ok_flag = bool(exe.get("trajectory_executable_ok", exe.get("ok", True)))
        faults = exe.get("faults") or exe.get("violations") or []
        report["executability"] = {
            k: exe[k]
            for k in (
                "trajectory_executable_ok",
                "ok",
                "faults",
                "violations",
                "summary",
                "peaks",
                "n_faults",
                "triggered_by",
            )
            if k in exe
        } or exe
    else:
        report["executability_raw"] = str(type(exe))
        warnings.append("返回结构非 dict")

    taxonomy = []
    for f in faults if isinstance(faults, list) else []:
        if isinstance(f, dict):
            taxonomy.append(
                {
                    "code": str(f.get("code") or f.get("type") or "unknown"),
                    "message": str(f.get("message") or f.get("msg") or f),
                    "joint": f.get("joint"),
                    "t": f.get("t"),
                }
            )
        else:
            taxonomy.append({"code": "unknown", "message": str(f)})

    # Collapse duplicate codes for a short readable list.
    codes: list[str] = []
    for item in taxonomy:
        c = str(item.get("code") or "unknown")
        if c not in codes:
            codes.append(c)

    gate = "PASS" if ok_flag else ("REJECT" if require else "WARN")
    report["gate"] = gate
    report["fault_taxonomy"] = taxonomy
    report["fault_codes"] = codes
    report["ui_blurb"] = (
        f"门禁 {gate}："
        + (
            "轨迹可执行，允许进入下发/导出。"
            if ok_flag
            else (
                "存在限幅/违例（"
                + (", ".join(codes[:6]) if codes else "见 taxonomy")
                + "），接臂前勿 Play。"
            )
        )
    )
    report["preference_stored"] = {
        "key": "gplus.require_executable",
        "value": require,
    }

    try:
        svc.gplus_prefs = getattr(svc, "gplus_prefs", {}) or {}
        svc.gplus_prefs["require_executable"] = require
        svc.gplus_prefs["last_gate"] = gate
    except Exception:  # noqa: BLE001
        pass

    return GResult(
        ok=ok_flag or not require,
        module_id="G3",
        mode=MODE_SERVER,
        title=META.title,
        report=report,
        artifacts=[{"kind": "exec_gate", "gate": gate, "taxonomy": taxonomy}],
        next_hw_steps=[
            "gate=PASS 后再 Client 下发",
            "REJECT 时界面应禁止 Play",
        ],
        warnings=warnings,
        error=None if (ok_flag or not require) else "门禁拒绝：轨迹未通过可执行性检查",
    )


def run_offline(svc: Any, *, params: Optional[dict[str, Any]] = None) -> GResult:
    return run(svc, params=params)


def materials_schema() -> dict[str, Any]:
    """G3 is server_service — params (not client materials)."""
    return {
        "module_id": "G3",
        "mode": "server_service",
        "params": {
            "require_executable": {"type": "boolean", "default": True},
            "include_tt": {"type": "boolean", "default": True},
            "adapter_id": {"type": "string", "default": "ec616_tt"},
            "v_lim": {"type": "number|list", "desc": "rad/s；省略=轨迹/默认"},
            "a_lim": {"type": "number|list", "desc": "rad/s²"},
            "j_lim": {"type": "number", "desc": "rad/s³"},
            "tol_frac": {"type": "number", "default": 0.02},
            "tt_t": {"type": "number"},
            "max_delta_deg": {"type": "number"},
            "stream_max_rad_s": {"type": "number"},
        },
        "semantics": "PASS 才放行；REJECT=失败分类可读；组合里收紧限幅演示 REJECT 为失败即通过",
    }


def hw_playbook() -> dict[str, Any]:
    steps = [
        {"ui": "规划短段", "api": "POST /api/plan/run"},
        {
            "ui": "G3 门禁 PASS",
            "api": "POST /api/gplus/modules/G3/run",
            "note": "require_executable=true + 软限幅",
        },
        {
            "ui": "G3 门禁 REJECT（演示）",
            "api": "POST /api/gplus/modules/G3/run",
            "note": "收紧 v_lim；REJECT 即本步通过",
        },
        {
            "ui": "可执行才导出",
            "api": "POST /api/execution/export",
            "note": "require_executable=true",
        },
    ]
    return teach_book(
        module_id="G3",
        client_recipe="ec616_gplus_g3",
        steps=steps,
        teach_steps=[
            {
                "title": "先规划出时间轨迹",
                "body": "G3 依赖 last_trajectory；空场景短段即可，Ctrl+Enter 规划。",
                "api": "POST /api/plan/run",
                "expect": "ok=true，摘要区出现轨迹长度",
                "ui": "中栏「规划」",
            },
            {
                "title": "G3 门禁应 PASS",
                "body": "G+ 点 G3「跑」；默认软限幅下对最近轨迹做 R3 可执行检查。",
                "api": "POST /api/gplus/modules/G3/run",
                "expect": "gate=PASS 或等价 ok",
                "ui": "G+ 卡 G3 → 运行",
            },
            {
                "title": "演示 REJECT（可选）",
                "body": "params 收紧速度上限；故意 REJECT 验证门禁会拦。",
                "api": "POST /api/gplus/modules/G3/run",
                "expect": "gate=REJECT；本步演示通过",
                "ui": "G+ 报告区看 gate 字段",
            },
            {
                "title": "可执行才导出",
                "body": "导出时带 require_executable=true，与 G3 决策一致。",
                "api": "POST /api/execution/export",
                "expect": "PASS 可导出；REJECT 应拒绝或警告",
                "ui": "执行页 → 导出",
            },
        ],
        materials_schema=materials_schema(),
    )
