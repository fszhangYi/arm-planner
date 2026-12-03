"""OLS / RLS least-squares on simplified per-joint dynamics (6-DOF lite)."""

from __future__ import annotations

import math
from typing import Any, Literal, Optional

import numpy as np

Method = Literal["ols", "rls"]

_SIGN_EPS = 1e-6


def _sign_vel(qd: float) -> float:
    if qd > _SIGN_EPS:
        return 1.0
    if qd < -_SIGN_EPS:
        return -1.0
    return 0.0


def _tau_scale(tau_unit: str) -> float:
    if str(tau_unit or "nm").lower() in ("permille", "milli", "mNm"):
        return 1e-3
    return 1.0


def _n_joints_from_samples(samples: list[dict[str, Any]]) -> int:
    for s in samples:
        tau = s.get("tau")
        if isinstance(tau, (list, tuple)) and tau:
            return len(tau)
        q = s.get("q")
        if isinstance(q, (list, tuple)) and q:
            return len(q)
    return 6


def _normalize_sample(
    raw: dict[str, Any],
    *,
    n_joints: int,
    tau_scale: float,
) -> Optional[dict[str, Any]]:
    q = raw.get("q")
    qd = raw.get("qd")
    qdd = raw.get("qdd")
    tau = raw.get("tau")
    if not all(isinstance(x, (list, tuple)) for x in (q, qd, qdd, tau)):
        return None
    if not (len(q) >= n_joints and len(qd) >= n_joints and len(qdd) >= n_joints and len(tau) >= n_joints):
        return None
    return {
        "t": float(raw.get("t") or 0.0),
        "q": [float(q[i]) for i in range(n_joints)],
        "qd": [float(qd[i]) for i in range(n_joints)],
        "qdd": [float(qdd[i]) for i in range(n_joints)],
        "tau": [float(tau[i]) * tau_scale for i in range(n_joints)],
    }


def _design_row(q: float, qd: float, qdd: float, *, include_gravity: bool) -> list[float]:
    row = [qdd, qd, _sign_vel(qd)]
    if include_gravity:
        row.extend([math.sin(q), math.cos(q)])
    return row


def _ols_joint(y: np.ndarray, X: np.ndarray) -> tuple[np.ndarray, float]:
    beta, *_ = np.linalg.lstsq(X, y, rcond=None)
    resid = y - X @ beta
    rms = float(np.sqrt(np.mean(resid**2))) if len(resid) else 0.0
    return beta, rms


def _rls_joint(y: np.ndarray, X: np.ndarray, *, lam: float = 0.999) -> tuple[np.ndarray, float]:
    """Batch RLS with forgetting factor (industrial lite; converges like OLS on static batch)."""
    n_feat = X.shape[1]
    P = np.eye(n_feat) * 1e4
    beta = np.zeros(n_feat)
    for i in range(len(y)):
        x = X[i : i + 1].T
        denom = lam + float(x.T @ P @ x)
        K = (P @ x) / denom
        err = y[i] - float(x.T @ beta)
        beta = beta + (K.flatten() * err)
        P = (P - K @ x.T @ P) / lam
    resid = y - X @ beta
    rms = float(np.sqrt(np.mean(resid**2))) if len(resid) else 0.0
    return beta, rms


def _matrix_cond(X: np.ndarray) -> float:
    """2-norm condition number; inf if rank-deficient."""
    if X.size == 0 or X.shape[0] < X.shape[1]:
        return float("inf")
    try:
        s = np.linalg.svd(X, compute_uv=False)
    except np.linalg.LinAlgError:
        return float("inf")
    smax = float(np.max(s)) if len(s) else 0.0
    smin = float(np.min(s)) if len(s) else 0.0
    if smin <= 0.0 or not math.isfinite(smin):
        return float("inf")
    return smax / smin


def _joint_excitation(
    qd: np.ndarray,
    qdd: np.ndarray,
    X: np.ndarray,
    *,
    std_qd_min: float,
    std_qdd_min: float,
    cond_warn: float,
    cond_fail: float,
) -> dict[str, Any]:
    std_qd = float(np.std(qd)) if len(qd) else 0.0
    std_qdd = float(np.std(qdd)) if len(qdd) else 0.0
    cond = _matrix_cond(X)
    low_motion = std_qd < std_qd_min and std_qdd < std_qdd_min
    ill = cond >= cond_fail or not math.isfinite(cond)
    weak = (not ill) and (cond >= cond_warn or low_motion)
    if ill or low_motion:
        status = "unidentifiable"
    elif weak:
        status = "weak"
    else:
        status = "ok"
    reasons: list[str] = []
    if std_qd < std_qd_min:
        reasons.append(f"std_qd={std_qd:.4g}<{std_qd_min}")
    if std_qdd < std_qdd_min:
        reasons.append(f"std_qdd={std_qdd:.4g}<{std_qdd_min}")
    if ill:
        reasons.append(f"cond={cond:.3g}≥fail")
    elif cond >= cond_warn:
        reasons.append(f"cond={cond:.3g}≥warn")
    return {
        "std_qd": std_qd,
        "std_qdd": std_qdd,
        "cond": cond if math.isfinite(cond) else None,
        "cond_inf": not math.isfinite(cond),
        "status": status,
        "identifiable": status == "ok",
        "reasons": reasons,
    }


def _physics_check(entry: dict[str, Any], *, i_min: float = 1e-9) -> dict[str, Any]:
    """Require I>0 and b≥0 (industrial lite)."""
    I = float(entry.get("I") or 0.0)
    b = float(entry.get("b") or 0.0)
    violations: list[str] = []
    if I <= i_min:
        violations.append(f"I={I:.4g}≤0")
    if b < 0.0:
        violations.append(f"b={b:.4g}<0")
    return {
        "ok": not violations,
        "violations": violations,
        "I_positive": I > i_min,
        "b_nonneg": b >= 0.0,
    }


def identify_from_samples(
    samples: list[dict[str, Any]],
    *,
    method: Method = "ols",
    n_joints: Optional[int] = None,
    tau_unit: str = "nm",
    include_gravity: bool = True,
    min_samples: int = 12,
    std_qd_min: float = 0.05,
    std_qdd_min: float = 0.1,
    cond_warn: float = 1.0e6,
    cond_fail: float = 1.0e10,
) -> dict[str, Any]:
    """Identify diagonal I, viscous b, Coulomb f, optional gravity sin/cos per joint.

    Also reports per-joint excitation (std_qd/std_qdd/cond) and physics (I>0, b≥0).
    """
    if not samples:
        return {"ok": False, "error": "no_samples", "n_samples": 0}

    scale = _tau_scale(tau_unit)
    nj = int(n_joints or _n_joints_from_samples(samples))
    rows: list[dict[str, Any]] = []
    for s in samples:
        if not isinstance(s, dict):
            continue
        norm = _normalize_sample(s, n_joints=nj, tau_scale=scale)
        if norm:
            rows.append(norm)

    warnings: list[str] = []

    if len(rows) < min_samples:
        return {
            "ok": False,
            "error": f"need_at_least_{min_samples}_samples",
            "n_samples": len(rows),
            "warnings": warnings,
        }

    joint_params: list[dict[str, Any]] = []
    residual_rms: list[float] = []
    excitation: list[dict[str, Any]] = []
    physics: list[dict[str, Any]] = []
    joint_solver = _rls_joint if method == "rls" else _ols_joint

    for j in range(nj):
        X_list: list[list[float]] = []
        y_list: list[float] = []
        qd_j = np.asarray([r["qd"][j] for r in rows], dtype=float)
        qdd_j = np.asarray([r["qdd"][j] for r in rows], dtype=float)
        for r in rows:
            X_list.append(
                _design_row(
                    r["q"][j],
                    r["qd"][j],
                    r["qdd"][j],
                    include_gravity=include_gravity,
                )
            )
            y_list.append(r["tau"][j])
        X = np.asarray(X_list, dtype=float)
        y = np.asarray(y_list, dtype=float)
        beta, rms = joint_solver(y, X)
        entry: dict[str, Any] = {
            "joint": j,
            "I": float(beta[0]),
            "b": float(beta[1]),
            "f": float(beta[2]),
        }
        X_used = X

        def _try_b_clamp(
            ent: dict[str, Any], X_src: np.ndarray, rms_src: float
        ) -> tuple[dict[str, Any], np.ndarray, float, dict[str, Any]]:
            """If I>0 but b<0, refit with b fixed at 0 (lite model salvage)."""
            phy0 = _physics_check(ent)
            if phy0["ok"]:
                return ent, X_src, rms_src, phy0
            if not (
                float(ent.get("I") or 0.0) > 1e-9 and float(ent.get("b") or 0.0) < 0.0
            ):
                return ent, X_src, rms_src, phy0
            # Columns: [qdd, qd, sign(qd), ...] — drop viscous qd column.
            X_b0 = np.column_stack([X_src[:, 0], X_src[:, 2:]])
            beta_b0, rms_b0 = joint_solver(y, X_b0)
            ent_b0: dict[str, Any] = {
                "joint": j,
                "I": float(beta_b0[0]),
                "b": 0.0,
                "f": float(beta_b0[1]),
                "b_clamped": True,
            }
            if ent.get("gravity_dropped"):
                ent_b0["gravity_dropped"] = True
            # Preserve optional gravity coeffs when the design still has them.
            if X_b0.shape[1] >= 4 and len(beta_b0) >= 4:
                ent_b0["g_sin"] = float(beta_b0[2])
                ent_b0["g_cos"] = float(beta_b0[3])
            phy_b0 = _physics_check(ent_b0)
            if phy_b0["ok"]:
                return ent_b0, X_b0, rms_b0, phy_b0
            return ent, X_src, rms_src, phy0

        if include_gravity and len(beta) >= 5:
            entry["g_sin"] = float(beta[3])
            entry["g_cos"] = float(beta[4])
            # Noisy/FD qdd + single-sine → gravity steals I. Also: NG raw fit
            # often has b<0 so phy_ng fails before b-clamp — cascade clamp on
            # both candidates, then prefer a physical NG when G collapses.
            beta_ng, rms_ng = joint_solver(y, X[:, :3])
            entry_ng: dict[str, Any] = {
                "joint": j,
                "I": float(beta_ng[0]),
                "b": float(beta_ng[1]),
                "f": float(beta_ng[2]),
                "gravity_dropped": True,
            }
            entry_g, X_g, rms_g, phy_g = _try_b_clamp(entry, X, rms)
            entry_ng, X_ng, rms_ng, phy_ng = _try_b_clamp(
                entry_ng, X[:, :3], rms_ng
            )
            I_g = abs(float(entry_g["I"]))
            I_ng = abs(float(entry_ng["I"]))
            collapsed = I_g < max(1e-3, 0.12 * max(I_ng, 1e-9))
            if phy_ng["ok"] and (not phy_g["ok"] or collapsed):
                warnings.append(
                    f"J{j} 重力项与 qdd 共线/拖垮惯性，已回退无重力辨识"
                    f"（I {entry['I']:.4g}→{entry_ng['I']:.4g}）"
                )
                if entry_ng.get("b_clamped"):
                    warnings.append(
                        f"J{j} 粘性 b 为负（常为未建模重力），已钳位 b=0 并重估 I/f"
                    )
                entry, X_used, rms = entry_ng, X_ng, rms_ng
            else:
                if entry_g.get("b_clamped") and not entry.get("b_clamped"):
                    warnings.append(
                        f"J{j} 粘性 b 为负（常为未建模重力），已钳位 b=0 并重估 I/f"
                    )
                entry, X_used, rms = entry_g, X_g, rms_g
        else:
            entry, X_used, rms, _ = _try_b_clamp(entry, X_used, rms)
            if entry.get("b_clamped"):
                warnings.append(
                    f"J{j} 粘性 b 为负（常为未建模重力），已钳位 b=0 并重估 I/f"
                )

        phy = _physics_check(entry)
        # Residual inertia salvage: when full/NG OLS still gives I≤0 (friction
        # dominates / collinear gravity), fit τ≈b·qd+f·sign then I = corr(res,qdd).
        if (not phy["ok"]) and float(entry.get("I") or 0.0) <= 1e-9 and X.shape[1] >= 3:
            X_fric = X[:, 1:3]
            beta_f, _ = joint_solver(y, X_fric)
            qdd_col = X[:, 0]
            den = float(qdd_col @ qdd_col)
            if den > 1e-12:
                res = y - X_fric @ beta_f
                I_res = float(res @ qdd_col) / den
                if I_res > 1e-9:
                    entry_res: dict[str, Any] = {
                        "joint": j,
                        "I": I_res,
                        "b": float(beta_f[0]),
                        "f": float(beta_f[1]),
                        "residual_inertia": True,
                    }
                    phy_res = _physics_check(entry_res)
                    if phy_res["ok"]:
                        y_hat = I_res * qdd_col + X_fric @ beta_f
                        rms_res = float(np.sqrt(np.mean(np.square(y - y_hat))))
                        warnings.append(
                            f"J{j} 全模型 I≤0，已用残差惯性 salvage"
                            f"（去摩擦后对 qdd 回归 I={I_res:.4g}）"
                        )
                        entry, X_used, rms, phy = (
                            entry_res,
                            X[:, :3],
                            rms_res,
                            phy_res,
                        )

        exc = _joint_excitation(
            qd_j,
            qdd_j,
            X_used if X_used.ndim == 2 else X,
            std_qd_min=float(std_qd_min),
            std_qdd_min=float(std_qdd_min),
            cond_warn=float(cond_warn),
            cond_fail=float(cond_fail),
        )
        entry["identifiable"] = bool(exc["identifiable"] and phy["ok"])
        entry["excitation_status"] = exc["status"]
        if phy["violations"]:
            entry["physics_violations"] = list(phy["violations"])

        joint_params.append(entry)
        residual_rms.append(rms)
        excitation.append({"joint": j, **exc})
        physics.append({"joint": j, **phy})

        if exc["status"] == "unidentifiable":
            warnings.append(
                f"J{j} 不可辨识：" + ",".join(exc["reasons"] or ["low_excitation"])
            )
        elif exc["status"] == "weak":
            warnings.append(f"J{j} 激励偏弱：" + ",".join(exc["reasons"] or ["weak"]))
        if phy["violations"]:
            warnings.append(f"J{j} 物理约束失败：" + ",".join(phy["violations"]))

    overall = float(np.sqrt(np.mean(np.square(residual_rms)))) if residual_rms else 0.0
    n_unident = sum(1 for e in excitation if e.get("status") == "unidentifiable")
    n_weak = sum(1 for e in excitation if e.get("status") == "weak")
    n_phys_fail = sum(1 for p in physics if not p.get("ok"))
    quality = {
        "n_identifiable": sum(1 for jp in joint_params if jp.get("identifiable")),
        "n_unidentifiable": n_unident,
        "n_weak_excitation": n_weak,
        "n_physics_fail": n_phys_fail,
        "physics_ok": n_phys_fail == 0,
        "excitation_ok": n_unident == 0,
        "thresholds": {
            "std_qd_min": float(std_qd_min),
            "std_qdd_min": float(std_qdd_min),
            "cond_warn": float(cond_warn),
            "cond_fail": float(cond_fail),
            "I_gt": 0.0,
            "b_ge": 0.0,
        },
    }
    # LS may still converge numerically; quality flags decide acceptance.
    return {
        "ok": True,
        "method": method,
        "n_joints": nj,
        "n_samples": len(rows),
        "tau_unit": tau_unit,
        "include_gravity": include_gravity,
        "params": {"joints": joint_params},
        "residual_rms": {
            "per_joint": residual_rms,
            "overall": overall,
        },
        "excitation": excitation,
        "physics": physics,
        "quality": quality,
        "warnings": warnings,
    }


def format_ident_gate_failure(
    ident: dict[str, Any],
    *,
    gate: Optional[str] = None,
    residual_nm_warn: Optional[float] = None,
    residual_nm_fail: Optional[float] = None,
    require_physics: bool = True,
    require_excitation: bool = True,
    max_joints: int = 6,
) -> dict[str, Any]:
    """Build a human-readable gate failure for UI / recipe toasts.

    Returns ``{error, message, reasons, joint_details, hints}``.
    """
    quality = (ident or {}).get("quality") or {}
    physics = (ident or {}).get("physics") or []
    excitation = (ident or {}).get("excitation") or []
    residual = (ident or {}).get("residual_rms") or {}
    overall = float(residual.get("overall") or 0.0)
    per_joint_rms = residual.get("per_joint") or []
    thr = quality.get("thresholds") or {}
    std_qd_min = thr.get("std_qd_min", 0.05)
    std_qdd_min = thr.get("std_qdd_min", 0.1)

    if not (ident or {}).get("ok"):
        raw_err = str((ident or {}).get("error") or "identify_failed")
        msg = {
            "no_samples": "辨识失败：没有可用 samples（请先跑④ pull 且 sample_dynamics=true）",
        }.get(raw_err)
        if msg is None and raw_err.startswith("need_at_least_"):
            msg = (
                f"辨识失败：有效采样不足（当前 {(ident or {}).get('n_samples', 0)}，"
                f"至少需要 {raw_err.replace('need_at_least_', '')}）。"
                "请加长激励 duration_s / 提高采样率，或检查④是否采到 τ。"
            )
        if msg is None:
            msg = f"辨识数值失败：{raw_err}"
        return {
            "error": raw_err,
            "message": msg,
            "reasons": [msg],
            "joint_details": [],
            "hints": [
                "确认④执行采到了非空 dynamics.samples",
                "激励幅值/频率过小会导致 qd/qdd 几乎为 0，无法辨识",
            ],
        }

    reasons: list[str] = []
    joint_details: list[str] = []
    hints: list[str] = []

    n_phys = int(quality.get("n_physics_fail") or 0)
    if n_phys == 0 and physics:
        n_phys = sum(1 for p in physics if isinstance(p, dict) and not p.get("ok"))
    n_unident = int(quality.get("n_unidentifiable") or 0)
    if n_unident == 0 and excitation:
        n_unident = sum(
            1
            for e in excitation
            if isinstance(e, dict) and e.get("status") == "unidentifiable"
        )
    n_weak = int(quality.get("n_weak_excitation") or 0)
    if n_weak == 0 and excitation:
        n_weak = sum(
            1 for e in excitation if isinstance(e, dict) and e.get("status") == "weak"
        )

    physics_ok = bool(quality.get("physics_ok", n_phys == 0))
    excitation_ok = bool(quality.get("excitation_ok", n_unident == 0))

    if residual_nm_fail is not None and overall >= float(residual_nm_fail):
        reasons.append(
            f"残差过大：overall RMS={overall:.4f} Nm ≥ fail 门槛 {float(residual_nm_fail):.3f} Nm"
            "（拟合误差高，参数不可信）"
        )
        hints.append(
            "检查 τ 单位（nm vs permille）、include_gravity 是否与采数一致；"
            "或加大激励多样性后再采"
        )
    elif residual_nm_warn is not None and overall >= float(residual_nm_warn):
        reasons.append(
            f"残差告警：overall RMS={overall:.4f} Nm ≥ warn 门槛 {float(residual_nm_warn):.3f} Nm"
        )

    if require_physics and (not physics_ok or n_phys > 0):
        reasons.append(
            f"物理约束未过：{n_phys} 轴违反 I>0 或 b≥0"
            "（负惯量/负粘滞通常表示激励不足或力矩噪声主导）"
        )
        hints.append(
            "加大 amplitude_rad / omega_rad_s（仍受 v_max/a_max 封顶），"
            "或延长 duration_s 提高有效激励"
        )

    if require_excitation and (not excitation_ok or n_unident > 0):
        reasons.append(
            f"激励/可辨识性未过：{n_unident} 轴判定为不可辨识"
            f"（std_qd<{std_qd_min} 且 std_qdd<{std_qdd_min}，或回归矩阵 cond 过大）"
        )
        hints.append(
            "不可辨识轴几乎没有速度/加速度变化：提高该轴激励幅值/频率，"
            "或确认 TT 执行未在接近静止区间被截断"
        )

    if n_weak > 0 and (gate == "WARN" or not reasons):
        reasons.append(
            f"弱激励：{n_weak} 轴激励偏弱（cond 偏高或运动幅度刚过阈值）"
        )
        if "延长激励" not in " ".join(hints):
            hints.append("弱激励轴可适当加大幅值/频率或延长采样后再交卷")

    # Per-joint detail lines (physics + excitation).
    phy_by_j = {
        int(p.get("joint")): p
        for p in physics
        if isinstance(p, dict) and p.get("joint") is not None
    }
    exc_by_j = {
        int(e.get("joint")): e
        for e in excitation
        if isinstance(e, dict) and e.get("joint") is not None
    }
    joint_ids = sorted(set(phy_by_j) | set(exc_by_j))
    shown = 0
    for j in joint_ids:
        if shown >= max(1, int(max_joints)):
            break
        bits: list[str] = []
        ph = phy_by_j.get(j) or {}
        ex = exc_by_j.get(j) or {}
        if require_physics and ph and not ph.get("ok"):
            bits.append(
                "物理失败[" + ",".join(ph.get("violations") or ["I/b"]) + "]"
            )
        st = str(ex.get("status") or "")
        if require_excitation and st == "unidentifiable":
            bits.append(
                "不可辨识[" + ",".join(ex.get("reasons") or [st]) + "]"
            )
        elif st == "weak":
            bits.append("弱激励[" + ",".join(ex.get("reasons") or [st]) + "]")
        if not bits:
            continue
        rms_j = ""
        if j < len(per_joint_rms):
            try:
                rms_j = f" · 残差RMS={float(per_joint_rms[j]):.4f}"
            except (TypeError, ValueError):
                rms_j = ""
        std_bits = ""
        if ex:
            try:
                std_bits = (
                    f" · std_qd={float(ex.get('std_qd') or 0):.4g}"
                    f"/std_qdd={float(ex.get('std_qdd') or 0):.4g}"
                )
            except (TypeError, ValueError):
                std_bits = ""
        joint_details.append(f"J{j}: " + "；".join(bits) + std_bits + rms_j)
        shown += 1

    if not reasons:
        if gate:
            reasons.append(f"质量门禁未通过（gate={gate}）")
        else:
            reasons.append("质量门禁未通过（物理约束或激励可辨识性）")

    # Deduplicate hints while preserving order.
    uniq_hints: list[str] = []
    for h in hints:
        if h and h not in uniq_hints:
            uniq_hints.append(h)
    if not uniq_hints:
        uniq_hints = [
            "查看 identification.physics / excitation 逐轴 reasons",
            "回到②加大激励或④重新采数后再跑⑤⑥",
        ]

    head = "；".join(reasons)
    detail = (" | ".join(joint_details)) if joint_details else ""
    tip = "建议：" + "；".join(uniq_hints[:3])
    parts = [p for p in (head, detail, tip) if p]
    message = " · ".join(parts)

    err_code = "physics_or_excitation_gate"
    if residual_nm_fail is not None and overall >= float(residual_nm_fail):
        err_code = "residual_or_quality_gate"
    if gate:
        err_code = f"gate_{str(gate).lower()}"

    return {
        "error": err_code,
        "message": message,
        "reasons": reasons,
        "joint_details": joint_details,
        "hints": uniq_hints,
        "summary": {
            "overall_rms_nm": overall,
            "n_physics_fail": n_phys,
            "n_unidentifiable": n_unident,
            "n_weak_excitation": n_weak,
            "gate": gate,
        },
    }


def synthesize_samples(
    *,
    n_joints: int = 6,
    n_samples: int = 80,
    seed: int = 42,
    noise_nm: float = 0.05,
    include_gravity: bool = True,
) -> tuple[dict[str, Any], list[dict[str, Any]]]:
    """Build ground-truth params and noisy samples for dry_run self-check."""
    rng = np.random.default_rng(seed)
    joints: list[dict[str, float]] = []
    for j in range(n_joints):
        joints.append(
            {
                "joint": j,
                "I": float(0.8 + 0.15 * j + rng.uniform(0, 0.1)),
                "b": float(0.05 + 0.01 * j),
                "f": float(0.2 + 0.05 * j),
                "g_sin": float(2.0 + 0.3 * j) if include_gravity else 0.0,
                "g_cos": float(0.5 + 0.1 * j) if include_gravity else 0.0,
            }
        )
    truth = {"joints": joints, "n_joints": n_joints, "synthetic": True}

    samples: list[dict[str, Any]] = []
    t = 0.0
    dt = 0.008
    for _ in range(n_samples):
        q = rng.uniform(-1.2, 1.2, size=n_joints)
        qd = rng.uniform(-1.5, 1.5, size=n_joints)
        qd = np.where(np.abs(qd) < 0.2, np.sign(qd) * 0.35 + rng.normal(0, 0.05, n_joints), qd)
        qdd = rng.uniform(-3.0, 3.0, size=n_joints)
        tau: list[float] = []
        for j, p in enumerate(joints):
            row = _design_row(float(q[j]), float(qd[j]), float(qdd[j]), include_gravity=include_gravity)
            coeffs = [p["I"], p["b"], p["f"]]
            if include_gravity:
                coeffs.extend([p["g_sin"], p["g_cos"]])
            val = float(np.dot(row, coeffs)) + rng.normal(0, noise_nm)
            tau.append(val)
        samples.append(
            {
                "t": t,
                "q": [float(x) for x in q],
                "qd": [float(x) for x in qd],
                "qdd": [float(x) for x in qdd],
                "tau": tau,
            }
        )
        t += dt
    return truth, samples


def _self_check() -> None:
    truth, samples = synthesize_samples(n_joints=6, n_samples=100)
    ident = identify_from_samples(samples, method="ols", min_samples=20)
    assert ident.get("ok"), ident
    q = ident.get("quality") or {}
    assert q.get("physics_ok"), ident.get("physics")
    assert q.get("excitation_ok"), ident.get("excitation")
    assert q.get("n_identifiable") == 6, q
    limits = {"I": 0.12, "b": 0.35, "f": 0.35, "g_sin": 0.15, "g_cos": 0.15}
    for gt, est in zip(truth["joints"], ident["params"]["joints"], strict=True):
        for key in ("I", "b", "f", "g_sin", "g_cos"):
            if key not in gt:
                continue
            rel = abs(est[key] - gt[key]) / max(abs(gt[key]), 1e-6)
            assert rel < limits.get(key, 0.2), f"joint {gt['joint']} {key}: {rel:.3f}"
    # Weak trajectory should be flagged unidentifiable / physics-fail on negatives.
    weak = [
        {
            "t": 0.008 * i,
            "q": [0.01 * i] * 6,
            "qd": [0.001] * 6,
            "qdd": [0.0] * 6,
            "tau": [0.01] * 6,
        }
        for i in range(30)
    ]
    bad = identify_from_samples(weak, method="ols", min_samples=12)
    assert bad.get("ok")
    assert (bad.get("quality") or {}).get("n_unidentifiable", 0) >= 1 or (
        bad.get("quality") or {}
    ).get("n_physics_fail", 0) >= 1


if __name__ == "__main__":
    _self_check()
    print("dynamics identify self-check OK")