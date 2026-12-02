"""G9 TOPP with diagonal torque feasibility (time scale after TOPP-lite).

Geometry unchanged: run ``topp_retime_path`` under v/a limits, then uniformly slow
the time law until simplified per-joint torques satisfy ``tau_max``.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any, Optional, Sequence

import numpy as np

from arm_planner.trajectory.topp_lite import _as_limits, _peaks_from_samples, topp_retime_path
from arm_planner.types import TimedTrajectory, TrajectorySample, utc_now_iso

_SIGN_EPS = 1e-6

DEFAULT_TAU_MAX_NM = 50.0
_MAX_TIME_SCALE = 256.0
_SCALE_TOL = 1e-4

# Conservative diagonal inertia model (Nm) when dynamics_source=urdf.
URDF_DIAGONAL_JOINTS: list[dict[str, float]] = [
    {"I": 2.2, "b": 0.12, "f": 0.6, "g_sin": 6.0, "g_cos": 1.2},
    {"I": 2.0, "b": 0.10, "f": 0.55, "g_sin": 5.5, "g_cos": 1.0},
    {"I": 1.6, "b": 0.08, "f": 0.45, "g_sin": 4.0, "g_cos": 0.9},
    {"I": 1.2, "b": 0.06, "f": 0.35, "g_sin": 2.8, "g_cos": 0.7},
    {"I": 0.9, "b": 0.05, "f": 0.25, "g_sin": 1.5, "g_cos": 0.4},
    {"I": 0.7, "b": 0.04, "f": 0.20, "g_sin": 1.0, "g_cos": 0.3},
]


def _sign_vel(qd: float) -> float:
    if qd > _SIGN_EPS:
        return 1.0
    if qd < -_SIGN_EPS:
        return -1.0
    return 0.0


def _normalize_joint_params(
    raw: Any, dof: int, *, source: str
) -> tuple[list[dict[str, float]], str]:
    joints: list[dict[str, float]] = []
    if isinstance(raw, dict):
        if isinstance(raw.get("joints"), list):
            joints = list(raw["joints"])
        elif isinstance(raw.get("params"), dict) and isinstance(
            raw["params"].get("joints"), list
        ):
            joints = list(raw["params"]["joints"])
    elif isinstance(raw, list):
        joints = list(raw)

    if len(joints) < dof and source == "urdf":
        base = list(URDF_DIAGONAL_JOINTS)
        joints = (joints + base)[:dof]
        while len(joints) < dof:
            joints.append(dict(base[len(joints) % len(base)]))
    elif len(joints) < dof:
        base = list(URDF_DIAGONAL_JOINTS)
        joints = (joints + base)[:dof]

    out: list[dict[str, float]] = []
    for j in range(dof):
        p = joints[j] if j < len(joints) and isinstance(joints[j], dict) else {}
        out.append(
            {
                "I": float(p.get("I", 1.0)),
                "b": float(p.get("b", 0.05)),
                "f": float(p.get("f", 0.2)),
                "g_sin": float(p.get("g_sin", 0.0)),
                "g_cos": float(p.get("g_cos", 0.0)),
            }
        )
    return out, source


def resolve_dynamics_params(
    *,
    dof: int,
    dynamics_source: str = "identified",
    dynamics: Optional[dict[str, Any]] = None,
    svc: Any = None,
) -> tuple[list[dict[str, float]], str]:
    """Load diagonal joint params from override dict, service store, or URDF-ish defaults."""
    src = str(dynamics_source or "identified").strip().lower()
    if src not in ("identified", "urdf"):
        src = "identified"

    if dynamics is not None:
        joints, _ = _normalize_joint_params(dynamics, dof, source=src)
        return joints, src

    if src == "urdf":
        return _normalize_joint_params({"joints": URDF_DIAGONAL_JOINTS}, dof, source="urdf")

    if svc is not None and hasattr(svc, "get_dynamics_params"):
        try:
            bag = svc.get_dynamics_params()
            for key in ("last", "stored"):
                block = bag.get(key)
                if isinstance(block, dict):
                    joints, _ = _normalize_joint_params(block, dof, source="identified")
                    if joints:
                        return joints, "identified"
        except Exception:  # noqa: BLE001
            pass
    if svc is not None:
        mem = getattr(svc, "last_dynamics_params", None)
        if isinstance(mem, dict):
            joints, _ = _normalize_joint_params(mem, dof, source="identified")
            return joints, "identified"

    return _normalize_joint_params({"joints": URDF_DIAGONAL_JOINTS}, dof, source="urdf")


def tau_diagonal_joint(
    q: float, qd: float, qdd: float, p: dict[str, float]
) -> float:
    tau = (
        float(p["I"]) * qdd
        + float(p["b"]) * qd
        + float(p["f"]) * _sign_vel(qd)
        + float(p.get("g_sin", 0.0)) * math.sin(q)
        + float(p.get("g_cos", 0.0)) * math.cos(q)
    )
    return float(tau)


def peak_torque_nm(
    samples: Sequence[TrajectorySample],
    joint_params: Sequence[dict[str, float]],
) -> tuple[list[float], float]:
    dof = len(joint_params)
    peak = np.zeros(dof, dtype=float)
    for s in samples:
        q = np.asarray(s.q, dtype=float).reshape(-1)
        qd = np.asarray(s.qd, dtype=float).reshape(-1)
        qdd = np.asarray(s.qdd, dtype=float).reshape(-1)
        for j in range(dof):
            if q.size <= j:
                continue
            tau = tau_diagonal_joint(
                float(q[j]), float(qd[j]) if qd.size > j else 0.0,
                float(qdd[j]) if qdd.size > j else 0.0,
                joint_params[j],
            )
            peak[j] = max(peak[j], abs(tau))
    peak_list = [round(float(x), 6) for x in peak.tolist()]
    peak_max = float(np.max(peak)) if peak.size else 0.0
    return peak_list, round(peak_max, 6)


def torque_within_limits(
    samples: Sequence[TrajectorySample],
    joint_params: Sequence[dict[str, float]],
    tau_max: np.ndarray,
) -> bool:
    peak, _ = peak_torque_nm(samples, joint_params)
    for j, p in enumerate(peak):
        if p > float(tau_max[j]) + 1e-9:
            return False
    return True


def _scaled_samples(
    samples: Sequence[TrajectorySample], scale: float
) -> list[TrajectorySample]:
    s = float(scale)
    inv = 1.0 / s
    inv2 = inv * inv
    return [
        TrajectorySample(
            t=float(sample.t) * s,
            q=list(sample.q),
            qd=[float(x) * inv for x in sample.qd],
            qdd=[float(x) * inv2 for x in sample.qdd],
        )
        for sample in samples
    ]


def time_scale_trajectory(traj: TimedTrajectory, scale: float) -> TimedTrajectory:
    s = float(scale)
    if s <= 0:
        raise ValueError("time scale 必须 > 0")
    if abs(s - 1.0) < 1e-15:
        out = TimedTrajectory(
            job_id=traj.job_id,
            method="topp_torque",
            dt=float(traj.dt),
            duration=float(traj.duration),
            n_samples=int(traj.n_samples),
            v_max=list(traj.v_max),
            a_max=list(traj.a_max),
            path_waypoints=int(traj.path_waypoints),
            densified_waypoints=int(traj.densified_waypoints),
            samples=list(traj.samples),
            warnings=list(traj.warnings or []),
            speed_scale=float(traj.speed_scale),
            j_max=float(traj.j_max),
            continuity=traj.continuity,
            created_at=utc_now_iso(),
        )
        return out
    new_samples = _scaled_samples(traj.samples, s)
    warnings = list(traj.warnings or [])
    warnings.append(f"TOPP-torque 匀减速 ×{s:.4f}（力矩可行化）")
    return TimedTrajectory(
        job_id=traj.job_id,
        method="topp_torque",
        dt=float(traj.dt) * s,
        duration=float(traj.duration) * s,
        n_samples=len(new_samples),
        v_max=list(traj.v_max),
        a_max=list(traj.a_max),
        path_waypoints=int(traj.path_waypoints),
        densified_waypoints=int(traj.densified_waypoints),
        samples=new_samples,
        warnings=warnings,
        speed_scale=float(traj.speed_scale) * s,
        j_max=float(traj.j_max),
        continuity=traj.continuity,
        created_at=utc_now_iso(),
    )


def _find_feasible_scale(
    base: TimedTrajectory,
    joint_params: list[dict[str, float]],
    tau_lim: np.ndarray,
) -> tuple[float, bool]:
    if torque_within_limits(base.samples, joint_params, tau_lim):
        return 1.0, True

    s_fail = 1.0
    s_ok: Optional[float] = None
    s_try = 2.0
    while s_try <= _MAX_TIME_SCALE:
        trial = _scaled_samples(base.samples, s_try)
        if torque_within_limits(trial, joint_params, tau_lim):
            s_ok = s_try
            break
        s_fail = s_try
        s_try *= 2.0

    if s_ok is None:
        return float(_MAX_TIME_SCALE), False

    lo, hi = s_fail, s_ok
    for _ in range(48):
        if hi - lo < _SCALE_TOL:
            break
        mid = 0.5 * (lo + hi)
        trial = _scaled_samples(base.samples, mid)
        if torque_within_limits(trial, joint_params, tau_lim):
            hi = mid
        else:
            lo = mid
    return float(hi), True


@dataclass
class ToppTorqueReport:
    ok: bool
    method: str = "topp_torque"
    duration_s: float = 0.0
    n_samples: int = 0
    densified_waypoints: int = 0
    path_waypoints: int = 0
    v_max: list[float] | None = None
    a_max: list[float] | None = None
    peak_qd_rad_s: list[float] | None = None
    peak_qdd_rad_s2: list[float] | None = None
    peak_qd_max_rad_s: float = 0.0
    peak_qdd_max_rad_s2: float = 0.0
    peak_tau_nm: list[float] | None = None
    peak_tau_max_nm: float = 0.0
    tau_max: list[float] | None = None
    torque_ok: bool = False
    scale_factor: float = 1.0
    dynamics_source: str = "identified"
    duration_lite_s: float = 0.0
    profile: str | None = None
    message: str = ""
    warnings: list[str] = field(default_factory=list)

    def to_dict(self) -> dict[str, Any]:
        return {
            "ok": self.ok,
            "method": self.method,
            "duration_s": self.duration_s,
            "n_samples": self.n_samples,
            "densified_waypoints": self.densified_waypoints,
            "path_waypoints": self.path_waypoints,
            "v_max": list(self.v_max or []),
            "a_max": list(self.a_max or []),
            "peak_qd_rad_s": list(self.peak_qd_rad_s or []),
            "peak_qdd_rad_s2": list(self.peak_qdd_rad_s2 or []),
            "peak_qd_max_rad_s": float(self.peak_qd_max_rad_s),
            "peak_qdd_max_rad_s2": float(self.peak_qdd_max_rad_s2),
            "peak_tau_nm": list(self.peak_tau_nm or []),
            "peak_tau_max_nm": float(self.peak_tau_max_nm),
            "tau_max": list(self.tau_max or []),
            "torque_ok": bool(self.torque_ok),
            "scale_factor": float(self.scale_factor),
            "dynamics_source": self.dynamics_source,
            "duration_lite_s": float(self.duration_lite_s),
            "profile": self.profile,
            "message": self.message,
            "warnings": list(self.warnings),
        }


def topp_torque_retime_path(
    waypoints: Sequence[Sequence[float]],
    *,
    job_id: str = "",
    v_max: float | Sequence[float] = 0.8,
    a_max: float | Sequence[float] = 1.2,
    dt: float = 0.02,
    densify_step: float = 0.08,
    profile: Optional[str] = None,
    tau_max: float | Sequence[float] = DEFAULT_TAU_MAX_NM,
    dynamics_source: str = "identified",
    dynamics: Optional[dict[str, Any]] = None,
    svc: Any = None,
) -> tuple[TimedTrajectory, ToppTorqueReport]:
    """TOPP-lite retime, then slow uniformly until diagonal torque limits hold."""
    base_traj, lite_rep = topp_retime_path(
        waypoints,
        job_id=job_id,
        v_max=v_max,
        a_max=a_max,
        dt=dt,
        densify_step=densify_step,
        profile=profile,
    )
    dof = len(base_traj.samples[0].q) if base_traj.samples else len(waypoints[0])
    tau_lim = _as_limits(tau_max, dof, "tau_max")
    joint_params, src = resolve_dynamics_params(
        dof=dof,
        dynamics_source=dynamics_source,
        dynamics=dynamics,
        svc=svc,
    )

    scale, feasible = _find_feasible_scale(base_traj, joint_params, tau_lim)
    traj = time_scale_trajectory(base_traj, scale) if scale > 1.0 + 1e-12 else base_traj
    traj.method = "topp_torque"
    if scale > 1.0 + 1e-12:
        traj.speed_scale = float(scale)

    peak_tau, peak_tau_max = peak_torque_nm(traj.samples, joint_params)
    torque_ok = feasible and torque_within_limits(traj.samples, joint_params, tau_lim)
    peak_qd, peak_qdd, peak_qd_max, peak_qdd_max = _peaks_from_samples(traj.samples, dof)

    warnings = list(lite_rep.warnings or []) + list(traj.warnings or [])
    if not torque_ok:
        warnings.append(
            f"力矩仍未满足限幅（peak={peak_tau_max:.2f} Nm，scale={scale:.3f}）"
        )
    else:
        warnings.append(
            f"TOPP-torque · T_lite={lite_rep.duration_s:.3f}s → T={traj.duration:.3f}s"
            f" · scale={scale:.4f} · peak|τ|={peak_tau_max:.2f} Nm"
        )

    rep = ToppTorqueReport(
        ok=lite_rep.ok and torque_ok,
        duration_s=float(traj.duration),
        n_samples=int(traj.n_samples),
        densified_waypoints=int(lite_rep.densified_waypoints),
        path_waypoints=int(lite_rep.path_waypoints),
        v_max=lite_rep.v_max,
        a_max=lite_rep.a_max,
        peak_qd_rad_s=peak_qd,
        peak_qdd_rad_s2=peak_qdd,
        peak_qd_max_rad_s=float(peak_qd_max),
        peak_qdd_max_rad_s2=float(peak_qdd_max),
        peak_tau_nm=peak_tau,
        peak_tau_max_nm=peak_tau_max,
        tau_max=tau_lim.tolist(),
        torque_ok=torque_ok,
        scale_factor=float(scale),
        dynamics_source=src,
        duration_lite_s=float(lite_rep.duration_s),
        profile=profile,
        message=(
            f"TOPP-torque 完成 T={traj.duration:.3f}s (lite={lite_rep.duration_s:.3f}s)"
            f" · τ_ok={torque_ok}"
        ),
        warnings=warnings,
    )
    traj.warnings = warnings
    return traj, rep