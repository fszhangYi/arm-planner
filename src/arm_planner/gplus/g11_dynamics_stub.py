"""G11 — 动力学辨识（Client 交卷力矩样本；服务端 OLS/RLS）。"""

from __future__ import annotations

from typing import Any, Optional

from arm_planner.dynamics.identify import (
    format_ident_gate_failure,
    identify_from_samples,
    synthesize_samples,
)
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
    ui_hint="Client 配方 ec616_gplus_g11（激励发生器+采 τ）；或 POST /api/model/dynamics/*",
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
            "std_qd_min": {
                "type": "number",
                "default": 0.05,
                "desc": "激励：std(qd) 低于且 std(qdd) 也低 → 不可辨识",
            },
            "std_qdd_min": {"type": "number", "default": 0.1},
            "cond_warn": {"type": "number", "default": 1e6},
            "cond_fail": {"type": "number", "default": 1e10},
            "require_physics": {
                "type": "boolean",
                "default": True,
                "desc": "I>0 且 b≥0；否则至少 WARN，严重则 FAIL",
            },
            "require_excitation": {
                "type": "boolean",
                "default": True,
                "desc": "存在不可辨识轴 → FAIL；仅弱激励 → WARN",
            },
        },
        "forbidden": "服务端不得伪造真机 samples（dry_run 除外）",
    }


def _gate_from_ident(
    ident: dict[str, Any],
    *,
    warn: float,
    fail: float,
    require_physics: bool = True,
    require_excitation: bool = True,
) -> str:
    """Residual + physics (I>0,b≥0) + excitation/condition gates."""
    if not ident.get("ok"):
        return "FAIL"
    overall = float((ident.get("residual_rms") or {}).get("overall") or 0.0)
    if overall >= fail:
        return "FAIL"

    quality = ident.get("quality") or {}
    physics = ident.get("physics") or []
    excitation = ident.get("excitation") or []

    n_phys_fail = int(quality.get("n_physics_fail") or 0)
    if n_phys_fail == 0 and physics:
        n_phys_fail = sum(1 for p in physics if not p.get("ok"))
    n_unident = int(quality.get("n_unidentifiable") or 0)
    if n_unident == 0 and excitation:
        n_unident = sum(1 for e in excitation if e.get("status") == "unidentifiable")
    n_weak = int(quality.get("n_weak_excitation") or 0)
    if n_weak == 0 and excitation:
        n_weak = sum(1 for e in excitation if e.get("status") == "weak")

    # Negative inertia / viscous: hard fail when required (unusable model).
    if require_physics and n_phys_fail > 0:
        return "FAIL"
    if require_excitation and n_unident > 0:
        return "FAIL"

    if overall >= warn:
        return "WARN"
    if require_excitation and n_weak > 0:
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
    require_physics = bool(materials.get("require_physics", True))
    require_excitation = bool(materials.get("require_excitation", True))
    std_qd_min = float(materials.get("std_qd_min", 0.05))
    std_qdd_min = float(materials.get("std_qdd_min", 0.1))
    cond_warn = float(materials.get("cond_warn", 1.0e6))
    cond_fail = float(materials.get("cond_fail", 1.0e10))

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
        std_qd_min=std_qd_min,
        std_qdd_min=std_qdd_min,
        cond_warn=cond_warn,
        cond_fail=cond_fail,
    )
    gate = _gate_from_ident(
        ident,
        warn=warn,
        fail=fail,
        require_physics=require_physics,
        require_excitation=require_excitation,
    )
    overall_ok = gate == "PASS"

    stored_path = None
    # Do not persist FAIL models (negative I/b or unidentifiable axes).
    if ident.get("ok") and persist and gate != "FAIL" and hasattr(svc, "set_dynamics_params"):
        try:
            payload = {
                "identified_at": ident,
                "params": ident.get("params"),
                "method": method,
                "tau_unit": tau_unit,
                "n_samples": ident.get("n_samples"),
                "dry_run": dry_run,
                "quality": ident.get("quality"),
                "gate": gate,
            }
            out = svc.set_dynamics_params(payload, persist=True)
            stored_path = out.get("persisted_to")
        except Exception as exc:  # noqa: BLE001
            ident.setdefault("warnings", []).append(f"persist: {exc}")
    elif persist and gate == "FAIL":
        ident.setdefault("warnings", []).append("gate=FAIL：跳过落盘")

    q = ident.get("quality") or {}
    blurb = (
        f"辨识 {ident.get('n_samples', 0)} 点 · {method.upper()} · "
        f"RMS {((ident.get('residual_rms') or {}).get('overall')):.3f} Nm · {gate}"
        f" · 可辨 {q.get('n_identifiable', '?')}/{ident.get('n_joints', '?')}"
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
        "excitation": ident.get("excitation"),
        "physics": ident.get("physics"),
        "quality": ident.get("quality"),
        "warnings": ident.get("warnings") or [],
        "persisted_to": stored_path,
        "synthetic_truth": synthetic_truth if dry_run else None,
        "ui_blurb": blurb,
        "acceptance_hint": {
            "residual_nm_warn": warn,
            "residual_nm_fail": fail,
            "require_physics": require_physics,
            "require_excitation": require_excitation,
            "std_qd_min": std_qd_min,
            "std_qdd_min": std_qdd_min,
            "note": "工业 lite：I>0、b≥0；激励看 std(qd)/std(qdd)/cond；非全动力学模型",
        },
    }

    try:
        store = getattr(svc, "gplus_last_analyze", None) or {}
        store["G11"] = report
        svc.gplus_last_analyze = store
    except Exception:  # noqa: BLE001
        pass

    err = None
    if not overall_ok:
        detail = format_ident_gate_failure(
            ident,
            gate=gate,
            residual_nm_warn=warn,
            residual_nm_fail=fail,
            require_physics=require_physics,
            require_excitation=require_excitation,
        )
        err = detail.get("message") or f"gate={gate} · 质量门禁未通过"
        report["gate_reasons"] = detail.get("reasons") or []
        report["gate_joint_details"] = detail.get("joint_details") or []
        report["gate_hints"] = detail.get("hints") or []
        report["failure_detail"] = detail
        # Prefer the long explanation in the top-level blurb for UI toast/cards.
        report["ui_blurb"] = err
        if gate == "WARN" and not detail.get("reasons"):
            err = f"gate=WARN · {err}"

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
        next_hw_steps=list(
            (report.get("gate_hints") or [])[
                :2
            ]
            or [
                "激励轨迹覆盖多关节速度与加速度象限",
                "GET /api/model/dynamics/params 核对落盘",
            ]
        ),
        warnings=list(ident.get("warnings") or []),
        error=err,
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
            "ui": "专用多正弦激励",
            "api": "POST /api/model/dynamics/excitation",
        },
        {"ui": "导出 EC 方言", "api": "POST /api/execution/export"},
        {
            "ui": "pull 执行并采动力学样本",
            "api": "POST /api/ec616/pull-run (sample_dynamics)",
        },
        {"ui": "本地辨识试算", "api": "POST /api/model/dynamics/identify"},
        {"ui": "交卷 analyze", "api": "POST /api/gplus/modules/G11/analyze"},
        {"ui": "读回参数", "api": "GET /api/model/dynamics/params"},
    ]
    return teach_book(
        module_id="G11",
        client_recipe="ec616_gplus_g11",
        steps=steps,
        teach_steps=[
            {
                "title": "加载构型",
                "body": "G11 落盘写入当前构型 dynamics.yaml。",
                "api": "POST /api/runtime/load-profile",
                "expect": "robot 已加载",
            },
            {
                "title": "专用激励发生器",
                "body": (
                    "配方②：多正弦激励。默认无接近/回程：center=当前角即起点，"
                    "时长微调使终点≈起点；限位 margin、v/a 封顶、碰撞复核。"
                ),
                "api": "POST /api/model/dynamics/excitation",
                "expect": "stored trajectory；collision ok",
            },
            {
                "title": "导出 EC 方言",
                "body": "配方③：激励轨迹 → ec616_tt；max_delta 限单步。",
                "api": "POST /api/execution/export",
                "expect": "n_commands>0",
            },
            {
                "title": "执行并采集样本",
                "body": "配方④：pull + sample_dynamics；R2 soft-limit/跟踪/急停仍生效。",
                "api": "POST /api/ec616/pull-run",
                "expect": "dynamics.samples；excitation=ec616_tt_pull",
            },
            {
                "title": "本地辨识 identify",
                "body": "配方⑤：试算 OLS/RLS + 物理/激励门禁（默认不 persist）。",
                "api": "POST /api/model/dynamics/identify",
                "expect": "ok + quality",
            },
            {
                "title": "交卷 analyze",
                "body": "配方⑥：G11/analyze 门禁 + 可选落盘。",
                "api": "POST /api/gplus/modules/G11/analyze",
                "expect": "gate PASS/WARN/FAIL",
            },
            {
                "title": "持久化与复核",
                "body": "成功写入 dynamics.yaml；GET params 复核。",
                "api": "GET /api/model/dynamics/params",
                "expect": "persisted_to 非空",
            },
        ],
        materials_schema=materials_schema(),
    )