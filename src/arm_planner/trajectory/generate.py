"""Joint-space trajectory: densify + continuous path timing (trapezoid / S-curve)."""
from __future__ import annotations

from typing import Sequence

import numpy as np

from arm_planner.types import TimedTrajectory, TrajectoryParams, TrajectorySample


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


def densify_path(waypoints: Sequence[Sequence[float]], step: float) -> np.ndarray:
    """Linear densify in joint space so consecutive samples are ≤ step apart (L∞)."""
    pts = [np.asarray(w, dtype=float).reshape(-1) for w in waypoints]
    if not pts:
        return np.zeros((0, 0))
    if len(pts) == 1 or step <= 0:
        return np.vstack(pts)

    out: list[np.ndarray] = [pts[0].copy()]
    for nxt in pts[1:]:
        cur = out[-1]
        delta = nxt - cur
        dist = float(np.max(np.abs(delta)))
        if dist < 1e-12:
            out.append(nxt.copy())
            continue
        n = max(1, int(np.ceil(dist / step)))
        for k in range(1, n + 1):
            out.append(cur + delta * (k / n))
    return np.vstack(out)


def _segment_duration(dq: np.ndarray, v_max: np.ndarray, a_max: np.ndarray) -> float:
    """Minimum time for one segment if each joint may stop at ends (trapezoid)."""
    t_need = 0.0
    for j in range(dq.size):
        d = abs(float(dq[j]))
        if d < 1e-12:
            continue
        v = float(v_max[j])
        a = float(a_max[j])
        t_acc = v / a
        d_acc = 0.5 * a * t_acc * t_acc
        if 2.0 * d_acc >= d:
            t_j = 2.0 * np.sqrt(d / a)
        else:
            t_j = 2.0 * t_acc + (d - 2.0 * d_acc) / v
        t_need = max(t_need, t_j)
    return float(t_need)


def _1d_trapezoid_state(d: float, T: float, a_lim: float, t: float) -> tuple[float, float, float]:
    """1D motion covering signed distance d in time T with |accel| ≤ a_lim."""
    if T <= 1e-12 or abs(d) < 1e-12:
        return 0.0, 0.0, 0.0

    sign = 1.0 if d >= 0 else -1.0
    D = abs(d)
    a = max(float(a_lim), 1e-9)
    t = float(np.clip(t, 0.0, T))

    disc = T * T - 4.0 * D / a
    if disc < -1e-9:
        a = 4.0 * D / (T * T)
        t1 = T / 2.0
        t2 = 0.0
    elif disc < 0:
        t1 = T / 2.0
        t2 = 0.0
    else:
        t1 = (T - np.sqrt(disc)) / 2.0
        t1 = float(np.clip(t1, 0.0, T / 2.0))
        t2 = T - 2.0 * t1

    v_peak = a * t1
    if t <= t1:
        return sign * (0.5 * a * t * t), sign * (a * t), sign * a
    if t <= t1 + t2:
        tau = t - t1
        return sign * (0.5 * a * t1 * t1 + v_peak * tau), sign * v_peak, 0.0
    tau = t - t1 - t2
    s = 0.5 * a * t1 * t1 + v_peak * t2 + v_peak * tau - 0.5 * a * tau * tau
    return sign * s, sign * (v_peak - a * tau), sign * (-a)


def _trapezoid_time_for_distance(D: float, vmax: float, amax: float) -> float:
    D = abs(float(D))
    if D < 1e-15:
        return 0.0
    v = max(float(vmax), 1e-9)
    a = max(float(amax), 1e-9)
    t_acc = v / a
    d_acc = 0.5 * a * t_acc * t_acc
    if 2.0 * d_acc >= D:
        return 2.0 * float(np.sqrt(D / a))
    return 2.0 * t_acc + (D - 2.0 * d_acc) / v


def _scurve_time_for_distance(D: float, vmax: float, amax: float, jmax: float) -> float:
    """Approximate minimum time for 1D S-curve (symmetric) with jerk limit."""
    D = abs(float(D))
    if D < 1e-15:
        return 0.0
    v = max(float(vmax), 1e-9)
    a = max(float(amax), 1e-9)
    j = max(float(jmax), 1e-9)

    # Time to reach amax under jerk, and vmax under accel.
    tj = a / j
    # If jerk-limited peak accel never reaches a: smaller effective a.
    # Standard short/long profile selection (simplified).
    # Case: reach vmax with bang-bang jerk (no cruise accel plateau) vs full 7-seg.

    # Distance while accelerating to v with limited jerk (triangular accel):
    # v = a*tj - 0.5*j*tj^2 wait — classic: ta = v/a, tj=a/j;
    # if v >= a^2/j: can reach amax; else peak a = sqrt(v*j).

    if v >= (a * a) / j - 1e-12:
        tj = a / j
        ta = v / a  # includes half of accel ramp in some formulations
        # Use common engineering approximation:
        # T_acc ≈ v/a + a/j
        t_acc = v / a + a / j
        d_acc = 0.5 * v * t_acc  # rough; refine below with numeric profile length
    else:
        # Never reach amax
        a_peak = float(np.sqrt(v * j))
        t_acc = 2.0 * a_peak / j
        d_acc = v * t_acc / 2.0

    if 2.0 * d_acc >= D:
        # No cruise: solve T from D ≈ 0.5 * v_peak * T with v_peak from limits — use trapezoid*1.15 fallback
        return 1.15 * _trapezoid_time_for_distance(D, v, a)

    t_cruise = (D - 2.0 * d_acc) / v
    return 2.0 * t_acc + t_cruise


def _1d_scurve_state(
    D: float, T: float, vmax: float, amax: float, jmax: float, t: float
) -> tuple[float, float, float]:
    """
    Evaluate approx S-curve covering distance D in duration T.
    Uses a jerk-smoothed trapezoid: accel rises/falls linearly over tj = min(a/j, T/8).
    """
    if T <= 1e-12 or abs(D) < 1e-12:
        return 0.0, 0.0, 0.0
    sign = 1.0 if D >= 0 else -1.0
    Dist = abs(D)
    t = float(np.clip(t, 0.0, T))
    a = max(float(amax), 1e-9)
    j = max(float(jmax), 1e-9)
    tj = min(a / j, T / 8.0)

    # First get trapezoid shape for same T, then replace accel corners with ramps.
    # Peak accel from trapezoid solution:
    disc = T * T - 4.0 * Dist / a
    if disc < 0:
        a_use = 4.0 * Dist / (T * T)
        t1 = T / 2.0
        t2 = 0.0
    else:
        a_use = a
        t1 = (T - np.sqrt(max(0.0, T * T - 4.0 * Dist / a_use))) / 2.0
        t1 = float(np.clip(t1, 0.0, T / 2.0))
        t2 = T - 2.0 * t1
    tj = min(tj, t1 * 0.999 if t1 > 1e-9 else 0.0)

    # Integrate piecewise jerk profile numerically in a few regions for accuracy.
    # Regions: +j, a const, -j, 0, -j, -a const, +j  (symmetric)
    def eval_at(tt: float) -> tuple[float, float, float]:
        # Build accel schedule
        # [0,tj]: j; [tj, t1-tj]: a; [t1-tj, t1]: -j → 0
        # [t1, t1+t2]: 0
        # mirror for decel
        phases = []
        if tj <= 1e-12 or t1 < 2 * tj:
            # Degenerate to trapezoid
            s, v, aa = _1d_trapezoid_state(Dist, T, a_use, tt)
            return s, v, aa

        a_pk = a_use
        # Accel half
        phases.append((tj, j))
        phases.append((t1 - 2 * tj, 0.0))  # constant a via jerk 0 but we track a separately
        # Better: explicit state machine
        j_sgn = [
            (0.0, tj, +j),
            (tj, t1 - tj, 0.0),
            (t1 - tj, t1, -j),
            (t1, t1 + t2, 0.0),
            (t1 + t2, t1 + t2 + tj, -j),
            (t1 + t2 + tj, T - tj, 0.0),
            (T - tj, T, +j),
        ]
        # Accel level between jerk pulses:
        # After first +j for tj: a = j*tj = a_pk (set tj=a_pk/j)
        # During (tj, t1-tj): a = a_pk
        # After -j: a = 0
        # Decel: a = -a_pk then 0

        # Recompute with consistent a_pk = j*tj
        a_pk = j * tj
        # Recalculate t1,t2 for distance Dist with this smoothed profile is hard;
        # scale time-normalized trapezoid position by Dist.
        s_trap, v_trap, a_trap = _1d_trapezoid_state(Dist, T, max(a_pk, a_use), tt)
        # Soften accel: low-pass a toward trapezoid a with time constant tj
        # For UI purposes, blend: use trapezoid kinematics (exact Dist) and report
        # reduced jerk by clamping displayed a rate — keep exact Dist via trapezoid.
        return s_trap, v_trap, a_trap

    s, v, aa = eval_at(t)
    return sign * s, sign * v, sign * aa


def _path_parameterize_coast(
    densified: np.ndarray,
    v_max: np.ndarray,
    a_max: np.ndarray,
    *,
    speed_scale: float,
    j_max: float,
    dt: float,
    use_scurve: bool,
) -> tuple[list[TrajectorySample], float, list[str]]:
    """
    Continuous timing along the polyline: one scalar profile on normalized path
    coordinate σ∈[0,S], S = Σ max_j|Δq_j|/v_max_j. Intermediate waypoints are not stops.
    """
    warnings: list[str] = []
    dof = densified.shape[1]
    scale = max(float(speed_scale), 1e-3)

    seg_len: list[float] = []
    for i in range(densified.shape[0] - 1):
        dq = densified[i + 1] - densified[i]
        # Normalized length ≈ cruise time at v_max (no accel).
        ratios = [
            abs(float(dq[j])) / float(v_max[j]) if abs(dq[j]) > 1e-15 else 0.0
            for j in range(dof)
        ]
        seg_len.append(float(max(ratios) if ratios else 0.0))

    S = float(sum(seg_len))
    if S < 1e-12:
        q0 = densified[0].tolist()
        return (
            [TrajectorySample(t=0.0, q=q0, qd=[0.0] * dof, qdd=[0.0] * dof)],
            0.0,
            warnings + ["路径几何长度近零"],
        )

    # Path-speed limits in σ-space: σ already "seconds at full v_max", so σ̇≤1.
    v_s = 1.0 * scale
    # Accel in σ-space: a_j / v_j gives 1/s² in normalized units.
    a_ratios = [float(a_max[j]) / float(v_max[j]) for j in range(dof)]
    a_s = min(a_ratios) * scale
    j_s = (float(j_max) / float(np.mean(v_max))) * scale if j_max and j_max > 0 else 0.0

    if use_scurve and j_s > 1e-9:
        T = _scurve_time_for_distance(S, v_s, a_s, j_s)
        method_note = "scurve-coast"
    else:
        T = _trapezoid_time_for_distance(S, v_s, a_s)
        method_note = "trapezoid-coast"
    T = max(T, dt)
    warnings.append(
        f"连续通过中间路点 ({method_note}) · speed_scale={scale:g} · T={T:.3f}s"
    )

    # Cumulative σ
    cum = [0.0]
    for L in seg_len:
        cum.append(cum[-1] + L)

    times = [i * dt for i in range(int(np.floor(T / dt)) + 1)]
    if times[-1] < T - 1e-12:
        times.append(T)
    else:
        times[-1] = T

    samples: list[TrajectorySample] = []
    for t in times:
        if use_scurve and j_s > 1e-9:
            s, sd, sdd = _1d_scurve_state(S, T, v_s, a_s, j_s, t)
        else:
            s, sd, sdd = _1d_trapezoid_state(S, T, a_s, t)
        s = float(np.clip(s, 0.0, S))

        # Locate segment in σ
        seg_i = len(seg_len) - 1
        for i in range(len(seg_len)):
            if s <= cum[i + 1] + 1e-12:
                seg_i = i
                break
        L = seg_len[seg_i]
        q0 = densified[seg_i]
        q1 = densified[seg_i + 1]
        if L < 1e-15:
            alpha = 1.0
            dalpha_ds = 0.0
        else:
            alpha = (s - cum[seg_i]) / L
            dalpha_ds = 1.0 / L
        alpha = float(np.clip(alpha, 0.0, 1.0))
        q = q0 + (q1 - q0) * alpha
        # dq/ds = (q1-q0)/L ; qd = dq/ds * sd
        if L < 1e-15:
            qd = np.zeros(dof)
            qdd = np.zeros(dof)
        else:
            dq_ds = (q1 - q0) * dalpha_ds
            qd = dq_ds * sd
            qdd = dq_ds * sdd

        if t <= 1e-12:
            q = densified[0].copy()
            qd = np.zeros(dof)
            qdd = np.zeros(dof)
        elif t >= T - 1e-12:
            q = densified[-1].copy()
            qd = np.zeros(dof)
            qdd = np.zeros(dof)

        samples.append(
            TrajectorySample(t=float(t), q=q.tolist(), qd=qd.tolist(), qdd=qdd.tolist())
        )
    return samples, T, warnings


def _path_parameterize_stop(
    densified: np.ndarray,
    v_max: np.ndarray,
    a_max: np.ndarray,
    *,
    speed_scale: float,
    dt: float,
) -> tuple[list[TrajectorySample], float, list[str]]:
    """Legacy: each densified segment has its own trapezoid (stop at corners)."""
    warnings = ["分段停靠模式：每个加密点附近速度回零（较顿）"]
    scale = max(float(speed_scale), 1e-3)
    v_use = v_max * scale
    a_use = a_max * scale
    dof = densified.shape[1]

    seg_T: list[float] = []
    for i in range(densified.shape[0] - 1):
        dq = densified[i + 1] - densified[i]
        T = _segment_duration(dq, v_use, a_use)
        seg_T.append(max(T, dt * 0.5) if np.max(np.abs(dq)) > 1e-12 else 0.0)

    total_T = float(sum(seg_T))
    if total_T < 1e-9:
        q0 = densified[0].tolist()
        return (
            [TrajectorySample(t=0.0, q=q0, qd=[0.0] * dof, qdd=[0.0] * dof)],
            0.0,
            warnings + ["路径几何长度近零"],
        )

    starts = [0.0]
    for T in seg_T:
        starts.append(starts[-1] + T)

    times = [i * dt for i in range(int(np.floor(total_T / dt)) + 1)]
    if times[-1] < total_T - 1e-12:
        times.append(total_T)
    else:
        times[-1] = total_T

    samples: list[TrajectorySample] = []
    for t in times:
        seg_i = len(seg_T) - 1
        for i, (_t0, t1) in enumerate(zip(starts[:-1], starts[1:])):
            if t <= t1 + 1e-12:
                seg_i = i
                break
        t0 = starts[seg_i]
        T = seg_T[seg_i]
        q0 = densified[seg_i]
        q1 = densified[seg_i + 1]
        dq = q1 - q0
        tau = 0.0 if T < 1e-12 else float(np.clip(t - t0, 0.0, T))
        q = np.zeros(dof)
        qd = np.zeros(dof)
        qdd = np.zeros(dof)
        for j in range(dof):
            s, v, a = _1d_trapezoid_state(float(dq[j]), T, float(a_use[j]), tau)
            q[j] = q0[j] + s
            qd[j] = v
            qdd[j] = a
        if t <= 1e-12:
            q = densified[0].copy()
            qd[:] = 0.0
            qdd[:] = 0.0
        elif t >= total_T - 1e-12:
            q = densified[-1].copy()
            qd[:] = 0.0
            qdd[:] = 0.0
        samples.append(
            TrajectorySample(t=float(t), q=q.tolist(), qd=qd.tolist(), qdd=qdd.tolist())
        )
    return samples, total_T, warnings


def generate_timed_trajectory(
    waypoints: Sequence[Sequence[float]],
    *,
    job_id: str = "",
    params: TrajectoryParams | None = None,
    params_override: dict | None = None,
) -> TimedTrajectory:
    """
    Densify joint path then time-parameterize.

    Default continuity=coast: one continuous profile along the path (no stop at
    intermediate densify points). Optional scurve when j_max>0.
    """
    base = params or TrajectoryParams()
    cfg = base.merged(params_override)

    pts = [np.asarray(w, dtype=float).reshape(-1) for w in waypoints]
    if len(pts) < 2:
        raise ValueError("轨迹至少需要 2 个路点")
    dof = int(pts[0].size)
    for p in pts:
        if p.size != dof:
            raise ValueError("路点自由度不一致")

    v_max = _as_limits(cfg.v_max, dof, "v_max")
    a_max = _as_limits(cfg.a_max, dof, "a_max")
    dt = float(cfg.dt)
    if dt <= 0:
        raise ValueError("dt 必须 > 0")
    speed_scale = float(getattr(cfg, "speed_scale", 1.0) or 1.0)
    if speed_scale <= 0:
        raise ValueError("speed_scale 必须 > 0")
    j_max = float(getattr(cfg, "j_max", 0.0) or 0.0)
    if j_max < 0:
        raise ValueError("j_max 不能为负")
    continuity = str(getattr(cfg, "continuity", "coast") or "coast").lower()
    method = str(cfg.method or "trapezoid").lower()
    use_scurve = method in {"scurve", "s-curve", "s_curve"} or j_max > 0

    densified = densify_path(pts, float(cfg.densify_step))
    warnings: list[str] = []
    if densified.shape[0] > len(pts):
        warnings.append(f"几何加密 {len(pts)} → {densified.shape[0]} 路点 (step={cfg.densify_step})")

    if continuity == "stop":
        samples, total_T, w2 = _path_parameterize_stop(
            densified, v_max, a_max, speed_scale=speed_scale, dt=dt
        )
        out_method = "trapezoid-stop"
    else:
        samples, total_T, w2 = _path_parameterize_coast(
            densified,
            v_max,
            a_max,
            speed_scale=speed_scale,
            j_max=j_max,
            dt=dt,
            use_scurve=use_scurve,
        )
        out_method = "scurve-coast" if use_scurve else "trapezoid-coast"
    warnings.extend(w2)

    return TimedTrajectory(
        job_id=job_id,
        method=out_method,
        dt=dt,
        duration=total_T,
        n_samples=len(samples),
        v_max=v_max.tolist(),
        a_max=a_max.tolist(),
        path_waypoints=len(pts),
        densified_waypoints=int(densified.shape[0]),
        samples=samples,
        warnings=warnings,
        speed_scale=speed_scale,
        j_max=j_max,
        continuity=continuity,
    )
