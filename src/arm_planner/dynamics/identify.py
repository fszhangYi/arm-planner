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


def identify_from_samples(
    samples: list[dict[str, Any]],
    *,
    method: Method = "ols",
    n_joints: Optional[int] = None,
    tau_unit: str = "nm",
    include_gravity: bool = True,
    min_samples: int = 12,
) -> dict[str, Any]:
    """Identify diagonal I, viscous b, Coulomb f, optional gravity sin/cos per joint."""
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

    if len(rows) < min_samples:
        return {
            "ok": False,
            "error": f"need_at_least_{min_samples}_samples",
            "n_samples": len(rows),
        }

    joint_params: list[dict[str, Any]] = []
    residual_rms: list[float] = []
    joint_solver = _rls_joint if method == "rls" else _ols_joint

    for j in range(nj):
        X_list: list[list[float]] = []
        y_list: list[float] = []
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
        if include_gravity and len(beta) >= 5:
            entry["g_sin"] = float(beta[3])
            entry["g_cos"] = float(beta[4])
        joint_params.append(entry)
        residual_rms.append(rms)

    overall = float(np.sqrt(np.mean(np.square(residual_rms)))) if residual_rms else 0.0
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
    limits = {"I": 0.12, "b": 0.35, "f": 0.35, "g_sin": 0.15, "g_cos": 0.15}
    for gt, est in zip(truth["joints"], ident["params"]["joints"], strict=True):
        for key in ("I", "b", "f", "g_sin", "g_cos"):
            if key not in gt:
                continue
            rel = abs(est[key] - gt[key]) / max(abs(gt[key]), 1e-6)
            assert rel < limits.get(key, 0.2), f"joint {gt['joint']} {key}: {rel:.3f}"


if __name__ == "__main__":
    _self_check()
    print("dynamics identify self-check OK")