"""G3 — 可执行性默认门禁（离线对最近轨迹跑检查并给出 gate 决策）。"""

from __future__ import annotations

from typing import Any, Optional

from arm_planner.gplus.base import MODE_SERVER, GMeta, GResult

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


def run(svc: Any, *, params: Optional[dict[str, Any]] = None) -> GResult:
    params = params or {}
    require = bool(params.get("require_executable", True))
    report: dict[str, Any] = {"require_executable": require}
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

    exe = None
    try:
        if hasattr(svc, "check_trajectory_executability"):
            exe = svc.check_trajectory_executability(
                store=True, triggered_by="g3_gplus"
            )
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
                    "code": f.get("code") or f.get("type") or "unknown",
                    "message": f.get("message") or f.get("msg") or str(f),
                }
            )
        else:
            taxonomy.append({"code": "unknown", "message": str(f)})

    gate = "PASS" if ok_flag else ("REJECT" if require else "WARN")
    report["gate"] = gate
    report["fault_taxonomy"] = taxonomy
    report["ui_blurb"] = (
        f"门禁 {gate}："
        + ("轨迹可执行，允许进入下发预览。" if ok_flag else "存在限幅/违例，接臂前勿 Play。")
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


def hw_playbook() -> dict[str, Any]:
    return {
        "module_id": "G3",
        "steps": [
            {"ui": "规划成功 → G3 门禁", "api": "POST /api/gplus/modules/G3/run"},
            {"ui": "PASS 后再下发", "note": "REJECT 禁止 Play"},
        ],
    }
