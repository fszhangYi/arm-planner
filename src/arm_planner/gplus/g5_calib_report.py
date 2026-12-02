"""G5 — 标定残差：客户端提交实测位姿，服务端做 FK 残差分析。"""

from __future__ import annotations

from typing import Any, Optional

from arm_planner.gplus.base import MODE_CLIENT, GMeta, GResult

META = GMeta(
    id="G5",
    title="标定残差报告",
    gap_ref="§3.3 / §3.4",
    roi="mid_high",
    mode=MODE_CLIENT,
    owner="client",
    summary="Client 提交示教实测位姿 + q；服务端做 FK 残差分析。无 measured 不做完整通过。",
    missing=["现场示教点黄金集固化", "残差趋势回归"],
    ui_hint="Client 采点 → POST G5/analyze；Planner 仅分析",
)


def materials_schema() -> dict[str, Any]:
    return {
        "module_id": "G5",
        "required": ["q", "measured_xyz"],
        "fields": {
            "q": {"type": "array", "desc": "关节角 rad"},
            "measured_xyz": {"type": "array", "desc": "示教/实测末端 xyz (m)"},
            "measured_rpy": {"type": "array", "desc": "可选实测 rpy (rad)"},
            "include_snapshot": {
                "type": "boolean",
                "default": True,
                "desc": "是否附带当前构型 R6 快照（服务端只读）",
            },
        },
    }


def analyze(svc: Any, *, materials: Optional[dict[str, Any]] = None) -> GResult:
    materials = materials or {}
    q = materials.get("q")
    measured_xyz = materials.get("measured_xyz")
    measured_rpy = materials.get("measured_rpy")
    warnings: list[str] = []

    if q is None or measured_xyz is None:
        return GResult(
            ok=False,
            module_id="G5",
            mode=MODE_CLIENT,
            title=META.title,
            error=(
                "完整 G5 需要 Client 提交 q + measured_xyz；"
                "服务端不假装已做现场残差"
            ),
            report={
                "incomplete": True,
                "materials_schema": materials_schema(),
            },
            next_hw_steps=["Client 示教采点后交卷 analyze"],
        )

    snap = None
    if bool(materials.get("include_snapshot", True)):
        try:
            if hasattr(svc, "get_calibration"):
                snap = svc.get_calibration()
        except Exception as exc:  # noqa: BLE001
            warnings.append(f"snapshot: {exc}")

    fk = None
    try:
        if hasattr(svc, "calibrate_fk_check"):
            fk = svc.calibrate_fk_check(
                list(q),
                measured_xyz=list(measured_xyz) if measured_xyz is not None else None,
                measured_rpy=list(measured_rpy) if measured_rpy is not None else None,
            )
        else:
            return GResult(
                ok=False,
                module_id="G5",
                mode=MODE_CLIENT,
                title=META.title,
                error="服务无 calibrate_fk_check",
            )
    except Exception as exc:  # noqa: BLE001
        return GResult(
            ok=False,
            module_id="G5",
            mode=MODE_CLIENT,
            title=META.title,
            error=f"FK 残差分析失败：{exc}",
            warnings=warnings,
        )

    ok = fk is not None
    if isinstance(fk, dict) and "ok" in fk:
        ok = bool(fk.get("ok"))

    report = {
        "snapshot": snap,
        "fk_check": fk,
        "measured_source": "client_submitted",
        "ui_blurb": (
            "G5 残差已分析（Client 交卷 measured）。"
            + ("通过。" if ok else "超限或失败，见 fk_check。")
        ),
        "acceptance_hint": {
            "pos_err_m_max": 0.005,
            "note": "与构型 fk_check_tolerance_m 对齐时可覆盖",
        },
    }
    try:
        store = getattr(svc, "gplus_last_analyze", None) or {}
        store["G5"] = report
        svc.gplus_last_analyze = store
    except Exception:  # noqa: BLE001
        pass

    return GResult(
        ok=ok,
        module_id="G5",
        mode=MODE_CLIENT,
        title=META.title,
        report=report,
        artifacts=[{"kind": "calib_report", "has_fk": fk is not None}],
        next_hw_steps=[
            "示教 3–5 点写入黄金集后批量交卷",
            "改 viz/TCP 后重跑对比",
        ],
        warnings=warnings,
        error=None if ok else "FK 残差未通过",
    )


def run(svc: Any, *, params: Optional[dict[str, Any]] = None) -> GResult:
    _ = (svc, params)
    return GResult(
        ok=False,
        module_id="G5",
        mode=MODE_CLIENT,
        title=META.title,
        error=(
            "G5 为 client_submit：无 measured 不做完整通过。"
            "请 POST /api/gplus/modules/G5/analyze"
        ),
        report={"incomplete": True, "materials_schema": materials_schema()},
        next_hw_steps=["Client 采点交卷"],
    )


def run_offline(svc: Any, *, params: Optional[dict[str, Any]] = None) -> GResult:
    return run(svc, params=params)


def hw_playbook() -> dict[str, Any]:
    return {
        "module_id": "G5",
        "steps": [
            {"ui": "加载构型", "api": "runtime/load-profile"},
            {"ui": "Client 示教采点", "note": "记录 q 与实测 xyz/rpy"},
            {
                "ui": "交卷残差分析",
                "api": "POST /api/gplus/modules/G5/analyze",
            },
        ],
        "materials_schema": materials_schema(),
    }
