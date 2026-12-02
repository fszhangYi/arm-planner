"""G9 TOPP-lite: fixed-geometry path retime (joint polyline, no torque).

Classic forward/backward pass on path parameter s. Geometry (waypoints) is
unchanged; only the time law changes. Not a full TOPP with torque/dynamics.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any, Optional, Sequence

import numpy as np

from arm_planner.trajectory.generate import densify_path
from arm_planner.types import TimedTrajectory, TrajectorySample, utc_now_iso


@dataclass
class ToppLiteReport:
    ok: bool
    method: str = "topp_lite"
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
    peak_sdot: float = 0.0
    profile: str | None = None
    message: str = ""
    warnings: list[str] | None = None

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
            "peak_sdot": float(self.peak_sdot),
            "profile": self.profile,
            "message": self.message,
            "warnings": list(self.warnings or []),
        }


def _as_limits(value: float | Sequence[float], dof: int, name: str) -> np.ndarray:
    arr = np.asarray(value, dtype=float).reshape(-1)
    if arr.size == 1:
        out = np.full(dof, float(arr[0]), dtype=float)
    elif arr.size == dof:
        out = arr.astype(float)
    else:
        raise ValueError(f"{name} 长度须为 1 或 DOF={dof}，收到 {arr.size}")
    if np.any(out <= 0):
        raise ValueError(f"{name} 必须全部 > 0")
    return out


def _peaks_from_samples(
    samples: Sequence[TrajectorySample], dof: int
) -> tuple[list[float], list[float], float, float]:
    peak_qd = np.zeros(dof, dtype=float)
    peak_qdd = np.zeros(dof, dtype=float)
    for s in samples:
        qd = np.asarray(s.qd, dtype=float).reshape(-1)
        qdd = np.asarray(s.qdd, dtype=float).reshape(-1)
        if qd.size >= dof:
            peak_qd = np.maximum(peak_qd, np.abs(qd[:dof]))
        if qdd.size >= dof:
            peak_qdd = np.maximum(peak_qdd, np.abs(qdd[:dof]))
    qd_max = float(np.max(peak_qd)) if peak_qd.size else 0.0
    qdd_max = float(np.max(peak_qdd)) if peak_qdd.size else 0.0
    return (
        [round(float(x), 6) for x in peak_qd.tolist()],
        [round(float(x), 6) for x in peak_qdd.tolist()],
        round(qd_max, 6),
        round(qdd_max, 6),
    )


def topp_retime_path(
    waypoints: Sequence[Sequence[float]],
    *,
    job_id: str = "",
    v_max: float | Sequence[float] = 0.8,
    a_max: float | Sequence[float] = 1.2,
    dt: float = 0.02,
    densify_step: float = 0.08,
    profile: Optional[str] = None,
) -> tuple[TimedTrajectory, ToppLiteReport]:
    """Time-optimal-ish retime along a fixed joint polyline (stop at ends)."""
    pts = [np.asarray(w, dtype=float).reshape(-1) for w in waypoints]
    if len(pts) < 2:
        raise ValueError("TOPP 至少需要 2 个路点")
    dof = int(pts[0].size)
    for p in pts:
        if int(p.size) != dof:
            raise ValueError("路点自由度不一致")

    vmax = _as_limits(v_max, dof, "v_max")
    amax = _as_limits(a_max, dof, "a_max")
    dt = float(dt)
    if dt <= 0:
        raise ValueError("dt 必须 > 0")

    densified = densify_path(pts, float(densify_step))
    n = int(densified.shape[0])
    warnings: list[str] = []
    if n > len(pts):
        warnings.append(f"几何加密 {len(pts)} → {n} 路点 (step={densify_step})")

    # Segment lengths (joint L2) and tangents.
    ds = np.zeros(n - 1, dtype=float)
    tangents = np.zeros((n - 1, dof), dtype=float)
    for i in range(n - 1):
        dq = densified[i + 1] - densified[i]
        L = float(np.linalg.norm(dq))
        ds[i] = L
        if L > 1e-12:
            tangents[i] = dq / L
        else:
            tangents[i] = 0.0

    # Max path speed at each segment from joint v limits: |u_j| * sdot <= v_j
    sdot_max = np.full(n - 1, np.inf, dtype=float)
    for i in range(n - 1):
        u = tangents[i]
        caps = []
        for j in range(dof):
            uj = abs(float(u[j]))
            if uj > 1e-12:
                caps.append(float(vmax[j]) / uj)
        sdot_max[i] = float(min(caps)) if caps else 0.0

    # Path accel bound (conservative): a_path <= min_j a_j / |u_j|
    a_path = np.full(n - 1, np.inf, dtype=float)
    for i in range(n - 1):
        u = tangents[i]
        caps = []
        for j in range(dof):
            uj = abs(float(u[j]))
            if uj > 1e-12:
                caps.append(float(amax[j]) / uj)
        a_path[i] = float(min(caps)) if caps else float(np.min(amax))

    # Forward pass
    sd = np.zeros(n, dtype=float)
    sd[0] = 0.0
    for i in range(n - 1):
        a = max(float(a_path[i]), 1e-9)
        L = float(ds[i])
        if L < 1e-15:
            sd[i + 1] = min(sd[i], float(sdot_max[i]))
            continue
        sd_acc = float(np.sqrt(max(sd[i] * sd[i] + 2.0 * a * L, 0.0)))
        sd[i + 1] = min(sd_acc, float(sdot_max[i]))

    # Backward pass (end at rest)
    sd[-1] = 0.0
    for i in range(n - 2, -1, -1):
        a = max(float(a_path[i]), 1e-9)
        L = float(ds[i])
        if L < 1e-15:
            sd[i] = min(sd[i], sd[i + 1], float(sdot_max[i]))
            continue
        sd_dec = float(np.sqrt(max(sd[i + 1] * sd[i + 1] + 2.0 * a * L, 0.0)))
        sd[i] = min(sd[i], sd_dec, float(sdot_max[i]))

    peak_sdot = float(np.max(sd)) if sd.size else 0.0

    # Segment times via average speed
    seg_T = np.zeros(n - 1, dtype=float)
    for i in range(n - 1):
        L = float(ds[i])
        if L < 1e-15:
            seg_T[i] = 0.0
            continue
        v0 = float(sd[i])
        v1 = float(sd[i + 1])
        v_avg = 0.5 * (v0 + v1)
        if v_avg < 1e-9:
            a = max(float(a_path[i]), 1e-9)
            seg_T[i] = float(np.sqrt(2.0 * L / a))
        else:
            seg_T[i] = L / v_avg
        seg_T[i] = max(float(seg_T[i]), dt * 0.25)

    total_T = float(np.sum(seg_T))
    if total_T < 1e-9:
        q0 = densified[0].tolist()
        samples = [
            TrajectorySample(t=0.0, q=q0, qd=[0.0] * dof, qdd=[0.0] * dof)
        ]
        peak_qd, peak_qdd, peak_qd_max, peak_qdd_max = _peaks_from_samples(samples, dof)
        traj = TimedTrajectory(
            job_id=job_id,
            method="topp_lite",
            dt=dt,
            duration=0.0,
            n_samples=1,
            v_max=vmax.tolist(),
            a_max=amax.tolist(),
            path_waypoints=len(pts),
            densified_waypoints=n,
            samples=samples,
            warnings=warnings + ["路径几何长度近零"],
            speed_scale=1.0,
            j_max=0.0,
            continuity="topp",
            created_at=utc_now_iso(),
        )
        rep = ToppLiteReport(
            ok=True,
            duration_s=0.0,
            n_samples=1,
            densified_waypoints=n,
            path_waypoints=len(pts),
            v_max=vmax.tolist(),
            a_max=amax.tolist(),
            peak_qd_rad_s=peak_qd,
            peak_qdd_rad_s2=peak_qdd,
            peak_qd_max_rad_s=peak_qd_max,
            peak_qdd_max_rad_s2=peak_qdd_max,
            peak_sdot=0.0,
            profile=profile,
            message="路径近零，跳过 TOPP",
            warnings=warnings,
        )
        return traj, rep

    starts = np.concatenate([[0.0], np.cumsum(seg_T)])
    times = [i * dt for i in range(int(np.floor(total_T / dt)) + 1)]
    if times[-1] < total_T - 1e-12:
        times.append(total_T)
    else:
        times[-1] = total_T

    samples: list[TrajectorySample] = []
    for t in times:
        seg_i = n - 2
        for i in range(n - 1):
            if t <= starts[i + 1] + 1e-12:
                seg_i = i
                break
        t0 = float(starts[seg_i])
        T = float(seg_T[seg_i])
        q0 = densified[seg_i]
        q1 = densified[seg_i + 1]
        v0 = float(sd[seg_i])
        v1 = float(sd[seg_i + 1])
        tau = 0.0 if T < 1e-12 else float(np.clip(t - t0, 0.0, T))
        if T < 1e-12 or float(ds[seg_i]) < 1e-15:
            alpha = 1.0
            sdot = 0.0
            sddot = 0.0
        else:
            a_seg = (v1 - v0) / T
            s_tau = v0 * tau + 0.5 * a_seg * tau * tau
            s_T = v0 * T + 0.5 * a_seg * T * T
            alpha = float(np.clip(s_tau / max(s_T, 1e-15), 0.0, 1.0))
            sdot = v0 + a_seg * tau
            sddot = a_seg

        q = q0 + (q1 - q0) * alpha
        L = float(ds[seg_i])
        if L < 1e-15:
            qd = np.zeros(dof)
            qdd = np.zeros(dof)
        else:
            u = tangents[seg_i]
            qd = u * sdot
            qdd = u * sddot

        if t <= 1e-12:
            q = densified[0].copy()
            qd = np.zeros(dof)
            qdd = np.zeros(dof)
        elif t >= total_T - 1e-12:
            q = densified[-1].copy()
            qd = np.zeros(dof)
            qdd = np.zeros(dof)

        samples.append(
            TrajectorySample(
                t=float(t), q=q.tolist(), qd=qd.tolist(), qdd=qdd.tolist()
            )
        )

    peak_qd, peak_qdd, peak_qd_max, peak_qdd_max = _peaks_from_samples(samples, dof)
    warnings.append(
        f"TOPP-lite 正反向扫描 · T={total_T:.3f}s · densified={n}"
        f" · peak|qd|={peak_qd_max:.3f} rad/s"
    )
    traj = TimedTrajectory(
        job_id=job_id,
        method="topp_lite",
        dt=dt,
        duration=total_T,
        n_samples=len(samples),
        v_max=vmax.tolist(),
        a_max=amax.tolist(),
        path_waypoints=len(pts),
        densified_waypoints=n,
        samples=samples,
        warnings=warnings,
        speed_scale=1.0,
        j_max=0.0,
        continuity="topp",
        created_at=utc_now_iso(),
    )
    rep = ToppLiteReport(
        ok=True,
        duration_s=total_T,
        n_samples=len(samples),
        densified_waypoints=n,
        path_waypoints=len(pts),
        v_max=vmax.tolist(),
        a_max=amax.tolist(),
        peak_qd_rad_s=peak_qd,
        peak_qdd_rad_s2=peak_qdd,
        peak_qd_max_rad_s=peak_qd_max,
        peak_qdd_max_rad_s2=peak_qdd_max,
        peak_sdot=round(peak_sdot, 6),
        profile=profile,
        message=f"TOPP-lite 完成 T={total_T:.3f}s",
        warnings=warnings,
    )
    return traj, rep
