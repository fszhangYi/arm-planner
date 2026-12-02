"""G11 — 动力学辨识（Client 交卷力矩样本；服务端 OLS/RLS）。"""

from __future__ import annotations

from typing import Any, Optional

from arm_planner.dynamics.identify import identify_from_samples, synthesize_samples
from arm_planner.gplus.base import MODE_CLIENT, GMeta, GResult
from arm_planner.gplus.teach import teach_book

META = GMeta(
    id="G11",
    title="动力学辨识（工业 lite）",
    gap_ref="§3.5",
    roi="low",
    mode=MODE_CLIENT,
    owner="client",
    summary=(
        "Client 提交 t/q/qd/qdd/tau 采样；"
        "服务端逐关节辨识 I、b、Coulomb f 与可选重力项；"
        "dry_run 可合成样本自洽演示。"
    ),
    missing=["全连杆耦合回归", "力传感器产品假设", "柔顺控制"],
    ui_hint="Client 配方 ec616_gplus_g11；或 POST /api/model/dynamics/*",
)


def materials_schema() -> dict[str, Any]:
    return {
        "module_id": "G11",
        "required": ["samples[{t,q,qd,qdd,tau}]"],
        "fields": {
            "samples": {
                "type": "array",
                "desc": "激励轨迹采样的关节状态与实测/估计力矩",
            },
            "t": {"type": "number", "desc": "时间戳 (s)"},
            "q": {"type": "array", "desc": "关节角 (rad)"},
            "qd": {"type": "array", "desc": "关节速度 (rad/s)"},
            "qdd": {"type": "array", "desc": "关节加速度 (rad/s²)"},
            "tau": {"type": "array", "desc": "关节力矩；tau_unit 决定单位"},
            "dry_run": {
                "type": "boolean",
                "default": False,
                "desc": "true 时用合成样本演示 identify 闭环",
            },
            "tau_unit": {
                "type": "string",
                "enum": ["nm", "permille"],
                "default": "nm",
            },
            "method": {
                "type": "string",
                "enum": ["ols", "rls"],
                "default": "ols",
            },
            "include_gravity": {"type": "boolean", "default": True},
            "persist": {
                "type": "boolean",
                "default": True,
                "desc": "辨识成功写入构型 dynamics.yaml",
            },
            "residual_nm_warn": {"type": "number", "default": 0.5},
            "residual_nm_fail": {"type": "number", "default": 2.0},
        },
        "forbidden": "服务端不得伪造真机 samples（dry_run 除外）",
    }


def _gate_from_residuals(
    ident: dict[str, Any],
    *,
    warn: float,
    fail: float,
) -> str:
    if not ident.get("ok"):
        return "FAIL"
    overall = float((ident.get("residual_rms") or {}).get("overall") or 0.0)
    if overall >= fail:
        return "FAIL"
    if overall >= warn:
        return "WARN"
    return "PASS"


def _samples_from_materials(materials: dict[str, Any]) -> list[dict[str, Any]]:
    raw = materials.get("samples")
    if isinstance(raw, list) and raw:
        return [s for s in raw if isinstance(s, dict)]
    return []


def analyze(svc: Any, *, materials: Optional[dict[str, Any]] = None) -> GResult:
    materials = materials or {}
    method = str(materials.get("method") or "ols").lower()
    if method not in ("ols", "rls"):
        method = "ols"
    tau_unit = str(materials.get("tau_unit") or "nm")
    include_gravity = bool(materials.get("include_gravity", True))
    warn = float(materials.get("residual_nm_warn", 0.5))
    fail = float(materials.get("residual_nm_fail", 2.0))
    dry_run = bool(materials.get("dry_run", False))
    persist = bool(materials.get("persist", True))

    samples = _samples_from_materials(materials)
    synthetic_truth: Optional[dict[str, Any]] = None

    if dry_run:
        synthetic_truth, samples = synthesize_samples(include_gravity=include_gravity)
    elif not samples:
        # Fall back to service record buffer if analyze called without inline samples.
        try:
            buf = svc.dynamics_recorded_samples() if hasattr(svc, "dynamics_recorded_samples") else []
            if buf:
                samples = list(buf)
        except Exception:  # noqa: BLE001
            samples = []

    if not samples:
        return GResult(
            ok=False,
            module_id="G11",
            mode=MODE_CLIENT,
            title=META.title,
            error="缺少 samples：请 Client 采力矩轨迹交卷，或 dry_run=true 演示",
            report={
                "incomplete": True,
                "gate": "INCOMPLETE",
                "materials_schema": materials_schema(),
                "ui_blurb": "待交卷：缺少动力学采样",
            },
            next_hw_steps=[
                "POST /api/model/dynamics/record/start → 采数 → record/stop",
                "POST /api/gplus/modules/G11/analyze 或 POST /api/model/dynamics/identify",
            ],
        )

    n_joints = None
    robot = getattr(svc, "robot", None)
    if robot is not None:
        try:
            summ = robot.summary()
            n_joints = int(getattr(summ, "n_joints", None) or summ.to_dict().get("n_joints") or 6)
        except Exception:  # noqa: BLE001
            n_joints = 6

    ident = identify_from_samples(
        samples,
        method=method,  # type: ignore[arg-type]
        n_joints=n_joints,
        tau_unit=tau_unit,
        include_gravity=include_gravity,
    )
    gate = _gate_from_residuals(ident, warn=warn, fail=fail)
    overall_ok = gate == "PASS"

    stored_path = None
    if ident.get("ok") and persist and hasattr(svc, "set_dynamics_params"):
        try:
            payload = {
                "identified_at": ident,
                "params": ident.get("params"),
                "method": method,
                "tau_unit": tau_unit,
                "n_samples": ident.get("n_samples"),
                "dry_run": dry_run,
            }
            out = svc.set_dynamics_params(payload, persist=True)
            stored_path = out.get("persisted_to")
        except Exception as exc:  # noqa: BLE001
            ident.setdefault("warnings", []).append(f"persist: {exc}")

    blurb = (
        f"辨识 {ident.get('n_samples', 0)} 点 · {method.upper()} · "
        f"RMS {((ident.get('residual_rms') or {}).get('overall')):.3f} Nm · {gate}"
        if ident.get("ok")
        else f"辨识失败 · {ident.get('error')} · {gate}"
    )

    report: dict[str, Any] = {
        "gate": gate,
        "method": method,
        "tau_unit": tau_unit,
        "dry_run": dry_run,
        "identification": ident,
        "params": ident.get("params"),
        "residual_rms": ident.get("residual_rms"),
        "persisted_to": stored_path,
        "synthetic_truth": synthetic_truth if dry_run else None,
        "ui_blurb": blurb,
        "acceptance_hint": {
            "residual_nm_warn": warn,
            "residual_nm_fail": fail,
            "note": "工业 lite：逐关节对角惯性 + 粘滞 + Coulomb；非全动力学模型",
        },
    }

    try:
        store = getattr(svc, "gplus_last_analyze", None) or {}
        store["G11"] = report
        svc.gplus_last_analyze = store
    except Exception:  # noqa: BLE001
        pass

    return GResult(
        ok=overall_ok,
        module_id="G11",
        mode=MODE_CLIENT,
        title=META.title,
        report=report,
        artifacts=[
            {
                "kind": "dynamics_ident",
                "gate": gate,
                "n_samples": ident.get("n_samples"),
                "method": method,
            }
        ],
        next_hw_steps=[
            "激励轨迹覆盖多关节速度与加速度象限",
            "GET /api/model/dynamics/params 核对落盘",
        ],
        warnings=list(ident.get("warnings") or []),
        error=None if overall_ok else f"残差门槛未达 PASS（gate={gate}）",
    )


def run(svc: Any, *, params: Optional[dict[str, Any]] = None) -> GResult:
    _ = (svc, params)
    return GResult(
        ok=False,
        module_id="G11",
        mode=MODE_CLIENT,
        title=META.title,
        error="G11 为 client_submit：请 POST /api/gplus/modules/G11/analyze",
        report={
            "incomplete": True,
            "gate": "INCOMPLETE",
            "materials_schema": materials_schema(),
            "ui_blurb": "请 Client 采力矩样本交卷",
        },
        next_hw_steps=["Client 配方 ec616_gplus_g11"],
    )


def run_offline(svc: Any, *, params: Optional[dict[str, Any]] = None) -> GResult:
    return run(svc, params=params)


def hw_playbook() -> dict[str, Any]:
    steps = [
        {"ui": "加载构型", "api": "POST /api/runtime/load-profile"},
        {
            "ui": "开始采数",
            "api": "POST /api/model/dynamics/record/start",
        },
        {
            "ui": "推送或批量提交 samples",
            "api": "POST /api/model/dynamics/record/samples",
        },
        {"ui": "停止采数", "api": "POST /api/model/dynamics/record/stop"},
        {"ui": "辨识交卷", "api": "POST /api/gplus/modules/G11/analyze"},
        {"ui": "读回参数", "api": "GET /api/model/dynamics/params"},
    ]
    return teach_book(
        module_id="G11",
        client_recipe="ec616_gplus_g11",
        steps=steps,
        teach_steps=[
            {
                "title": "Planner 加载构型",
                "body": "G11 辨识结果写入当前构型 dynamics.yaml；需先 load-profile。",
                "api": "POST /api/runtime/load-profile",
                "expect": "robot 已加载",
            },
            {
                "title": "Client 激励采力矩",
                "body": "配方 ec616_gplus_g11：record/start → 激励运动 → samples → stop。",
                "api": "Client recipe ec616_gplus_g11",
                "expect": "samples 含 t,q,qd,qdd,tau",
            },
            {
                "title": "交卷 OLS/RLS 辨识",
                "body": "POST G11/analyze；dry_run 可用合成样本验收算法。",
                "api": "POST /api/gplus/modules/G11/analyze",
                "expect": "gate PASS/WARN/FAIL + residual_rms",
            },
            {
                "title": "持久化与复核",
                "body": "成功辨识写入 profile dynamics.yaml；GET params 复核。",
                "api": "GET /api/model/dynamics/params",
                "expect": "persisted_to 非空",
            },
        ],
        materials_schema=materials_schema(),
    )