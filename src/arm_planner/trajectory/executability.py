"""Trajectory executability checks (vel/acc/jerk + optional EC TT dialect).

Server-side only — never talks to hardware. Used by planning service APIs and
optional export gating (require_executable).
"""
from __future__ import annotations

import math
from typing import Any, Optional, Sequence

import numpy as np

from arm_planner.types import TimedTrajectory, TrajectorySample


# Stable fault codes (align with §7.7)
SOFT_LIMIT = "SOFT_LIMIT"
VEL_LIMIT = "VEL_LIMIT"
ACC_LIMIT = "ACC_LIMIT"
JERK_LIMIT = "JERK_LIMIT"
TT_DELTA = "TT_DELTA"
TT_RATE = "TT_RATE"
NO_TRAJECTORY = "NO_TRAJECTORY"


def _as_lim_vec(
    value: float | Sequence[float] | None,
    dof: int,
    fallback: float | Sequence[float],
) -> np.ndarray:
    src = fallback if value is None else value
    arr = np.asarray(src, dtype=float).reshape(-1)
    if arr.size == 1:
        return np.full(dof, float(arr[0]), dtype=float)
    if arr.size >= dof:
        return arr[:dof].astype(float)
    out = np.full(dof, float(arr[0]) if arr.size else 1.0, dtype=float)
    out[: arr.size] = arr
    return out


def _fault(
    code: str,
    *,
    message: str,
    t: Optional[float] = None,
    joint: Optional[int] = None,
    value: Optional[float] = None,
    limit: Optional[float] = None,
    extra: Optional[dict[str, Any]] = None,
) -> dict[str, Any]:
    item: dict[str, Any] = {"code": code, "message": message}
    if t is not None:
        item["t"] = round(float(t), 6)
    if joint is not None:
        item["joint"] = int(joint)
    if value is not None:
        item["value"] = round(float(value), 6)
    if limit is not None:
        item["limit"] = round(float(limit), 6)
    if extra:
        item.update(extra)
    return item


def check_timed_l1(
    traj: TimedTrajectory,
    *,
    q_min: Optional[Sequence[float]] = None,
    q_max: Optional[Sequence[float]] = None,
    v_lim: float | Sequence[float] | None = None,
    a_lim: float | Sequence[float] | None = None,
    j_lim: float | None = None,
    tol_frac: float = 0.02,
    max_faults: int = 32,
    strict_jerk: bool = False,
) -> dict[str, Any]:
    """L1: soft limits + peak |qd|/|qdd|/numeric jerk vs limits.

    Numeric jerk from Δqdd/Δt spikes on trapezoid corners (generator's scurve is
    approximate). Default ``strict_jerk=False`` records JERK hits as warnings;
    pass ``strict_jerk=True`` (or explicit j_lim override at API) to hard-fail.
    """
    samples = list(traj.samples or [])
    if not samples:
        return {
            "ok": False,
            "layer": "L1",
            "faults": [
                _fault(NO_TRAJECTORY, message="轨迹无采样点"),
            ],
            "peaks": {},
            "limits": {},
            "n_samples": 0,
        }

    dof = len(samples[0].q)
    v_use = _as_lim_vec(v_lim, dof, traj.v_max if traj.v_max else 1.0)
    a_use = _as_lim_vec(a_lim, dof, traj.a_max if traj.a_max else 2.0)
    j_cfg = traj.j_max if j_lim is None else float(j_lim)
    j_use = float(j_cfg) if j_cfg and float(j_cfg) > 0 else 0.0
    tol_v = 1.0 + max(0.0, float(tol_frac))
    tol_a = tol_v
    tol_j = tol_v

    qmin = (
        np.asarray(q_min, dtype=float).reshape(-1)[:dof]
        if q_min is not None and len(q_min) >= dof
        else None
    )
    qmax = (
        np.asarray(q_max, dtype=float).reshape(-1)[:dof]
        if q_max is not None and len(q_max) >= dof
        else None
    )

    faults: list[dict[str, Any]] = []
    peak_qd = np.zeros(dof)
    peak_qdd = np.zeros(dof)
    peak_jerk = 0.0
    soft_hits = 0
    vel_hits = 0
    acc_hits = 0
    jerk_hits = 0

    prev_qdd: Optional[np.ndarray] = None
    prev_t: Optional[float] = None

    for s in samples:
        q = np.asarray(s.q[:dof], dtype=float)
        qd = np.asarray(s.qd[:dof], dtype=float)
        qdd = np.asarray(s.qdd[:dof], dtype=float)
        t = float(s.t)

        peak_qd = np.maximum(peak_qd, np.abs(qd))
        peak_qdd = np.maximum(peak_qdd, np.abs(qdd))

        if qmin is not None and qmax is not None:
            for j in range(dof):
                if q[j] < qmin[j] - 1e-9 or q[j] > qmax[j] + 1e-9:
                    soft_hits += 1
                    if len(faults) < max_faults:
                        faults.append(
                            _fault(
                                SOFT_LIMIT,
                                message=f"关节{j} 越软限位",
                                t=t,
                                joint=j,
                                value=float(q[j]),
                                limit=float(qmin[j] if q[j] < qmin[j] else qmax[j]),
                            )
                        )

        for j in range(dof):
            lim = float(v_use[j]) * tol_v
            if abs(qd[j]) > lim + 1e-12:
                vel_hits += 1
                if len(faults) < max_faults:
                    faults.append(
                        _fault(
                            VEL_LIMIT,
                            message=f"关节{j} |qd| 超限",
                            t=t,
                            joint=j,
                            value=float(abs(qd[j])),
                            limit=float(v_use[j]),
                        )
                    )
            lim_a = float(a_use[j]) * tol_a
            if abs(qdd[j]) > lim_a + 1e-12:
                acc_hits += 1
                if len(faults) < max_faults:
                    faults.append(
                        _fault(
                            ACC_LIMIT,
                            message=f"关节{j} |qdd| 超限",
                            t=t,
                            joint=j,
                            value=float(abs(qdd[j])),
                            limit=float(a_use[j]),
                        )
                    )

        if j_use > 0 and prev_qdd is not None and prev_t is not None:
            dt = max(t - prev_t, 1e-9)
            jerk_vec = (qdd - prev_qdd) / dt
            j_peak = float(np.max(np.abs(jerk_vec)))
            peak_jerk = max(peak_jerk, j_peak)
            if j_peak > j_use * tol_j + 1e-12:
                jerk_hits += 1
                if strict_jerk and len(faults) < max_faults:
                    j_arg = int(np.argmax(np.abs(jerk_vec)))
                    faults.append(
                        _fault(
                            JERK_LIMIT,
                            message=f"估计 |jerk| 超限（关节{j_arg}）",
                            t=t,
                            joint=j_arg,
                            value=j_peak,
                            limit=j_use,
                        )
                    )

        prev_qdd = qdd
        prev_t = t

    # Deduplicate by code for summary counts; keep first N detail faults.
    peak_qd_max = float(np.max(peak_qd)) if peak_qd.size else 0.0
    peak_qdd_max = float(np.max(peak_qdd)) if peak_qdd.size else 0.0

    warnings: list[str] = []
    if soft_hits > max_faults or vel_hits > max_faults or acc_hits > max_faults:
        warnings.append("faults 已截断至 max_faults；见 hit_counts")
    if j_use > 0 and jerk_hits and not strict_jerk:
        warnings.append(
            f"估计 jerk 超 j_lim={j_use:g} 共 {jerk_hits} 次（梯形拐角尖峰；"
            "strict_jerk=false 仅警告；POST 显式 j_lim 可硬失败）"
        )

    ok = len(faults) == 0
    return {
        "ok": ok,
        "layer": "L1",
        "faults": faults,
        "faults_truncated": (
            soft_hits + vel_hits + acc_hits + (jerk_hits if strict_jerk else 0)
        )
        > len(faults),
        "hit_counts": {
            SOFT_LIMIT: soft_hits,
            VEL_LIMIT: vel_hits,
            ACC_LIMIT: acc_hits,
            JERK_LIMIT: jerk_hits,
        },
        "peaks": {
            "qd_rad_s": [round(float(x), 6) for x in peak_qd.tolist()],
            "qdd_rad_s2": [round(float(x), 6) for x in peak_qdd.tolist()],
            "qd_max_rad_s": round(peak_qd_max, 6),
            "qdd_max_rad_s2": round(peak_qdd_max, 6),
            "jerk_max_rad_s3": round(peak_jerk, 6) if j_use > 0 else None,
            "qd_max_deg_s": round(math.degrees(peak_qd_max), 3),
            "qdd_max_deg_s2": round(math.degrees(peak_qdd_max), 2),
        },
        "limits": {
            "v_lim_rad_s": [round(float(x), 6) for x in v_use.tolist()],
            "a_lim_rad_s2": [round(float(x), 6) for x in a_use.tolist()],
            "j_lim_rad_s3": round(j_use, 6) if j_use > 0 else None,
            "tol_frac": float(tol_frac),
            "strict_jerk": bool(strict_jerk),
            "q_min": [round(float(x), 6) for x in qmin.tolist()] if qmin is not None else None,
            "q_max": [round(float(x), 6) for x in qmax.tolist()] if qmax is not None else None,
        },
        "n_samples": len(samples),
        "duration_s": round(float(traj.duration), 6),
        "dt": float(traj.dt),
        "warnings": warnings,
        "trajectory_executable_ok": ok,
    }


def check_tt_l2(
    samples: Sequence[TrajectorySample],
    *,
    tt_t: float = 0.008,
    max_delta_deg: float = 2.0,
    stream_max_rad_s: float = 0.5,
    joint_offset_rad: Optional[Sequence[float]] = None,
    joint_signs: Optional[Sequence[float]] = None,
    max_faults: int = 32,
) -> dict[str, Any]:
    """L2: resample onto TT grid and check Δq / rate (EC616 dialect)."""
    from arm_planner.adapters.cs66_servoj import (
        _apply_machine_map,
        _finite6,
        _lerp_sample,
    )

    if not samples:
        return {
            "ok": False,
            "layer": "L2",
            "faults": [_fault(NO_TRAJECTORY, message="无采样可做 TT 检查")],
            "tt_t": float(tt_t),
            "n_tt": 0,
        }

    duration = float(samples[-1].t)
    dt = max(float(tt_t), 1e-4)
    n_steps = max(1, int(math.ceil(duration / dt)) + 1)
    max_delta_rad = math.radians(float(max_delta_deg))
    rate_lim = max(float(stream_max_rad_s), 1e-6)

    offset = [float(x) for x in (joint_offset_rad or [0.0] * 6)[:6]]
    while len(offset) < 6:
        offset.append(0.0)
    signs = [float(x) for x in (joint_signs or [1.0] * 6)[:6]]
    while len(signs) < 6:
        signs.append(1.0)

    faults: list[dict[str, Any]] = []
    delta_hits = 0
    rate_hits = 0
    peak_delta_deg = 0.0
    peak_rate = 0.0
    prev: Optional[list[float]] = None

    for i in range(n_steps):
        t = min(duration, i * dt)
        q_model, _qd, _qdd = _lerp_sample(list(samples), t)
        q_m = _apply_machine_map(
            _finite6(q_model), offset=offset, signs=signs
        )
        if prev is not None:
            deltas = [abs(q_m[j] - prev[j]) for j in range(6)]
            dmax = max(deltas) if deltas else 0.0
            rate = dmax / dt
            peak_delta_deg = max(peak_delta_deg, math.degrees(dmax))
            peak_rate = max(peak_rate, rate)
            if dmax > max_delta_rad + 1e-12:
                delta_hits += 1
                if len(faults) < max_faults:
                    faults.append(
                        _fault(
                            TT_DELTA,
                            message="TT 邻步 |Δq| 超 max_delta_deg",
                            t=t,
                            value=math.degrees(dmax),
                            limit=float(max_delta_deg),
                            extra={"i": i},
                        )
                    )
            if rate > rate_lim + 1e-12:
                rate_hits += 1
                if len(faults) < max_faults:
                    faults.append(
                        _fault(
                            TT_RATE,
                            message="TT 邻步 |Δq|/tt_t 超 stream_max_rad_s",
                            t=t,
                            value=rate,
                            limit=rate_lim,
                            extra={"i": i},
                        )
                    )
        prev = q_m

    ok = len(faults) == 0
    return {
        "ok": ok,
        "layer": "L2",
        "adapter_hint": "ec616_tt",
        "faults": faults,
        "faults_truncated": (delta_hits + rate_hits) > len(faults),
        "hit_counts": {TT_DELTA: delta_hits, TT_RATE: rate_hits},
        "tt_t": dt,
        "n_tt": n_steps,
        "peaks": {
            "tt_delta_max_deg": round(peak_delta_deg, 4),
            "tt_rate_max_rad_s": round(peak_rate, 6),
        },
        "limits": {
            "max_delta_deg": float(max_delta_deg),
            "stream_max_rad_s": rate_lim,
        },
        "trajectory_executable_ok": ok,
    }


def check_executability(
    traj: TimedTrajectory,
    *,
    q_min: Optional[Sequence[float]] = None,
    q_max: Optional[Sequence[float]] = None,
    v_lim: float | Sequence[float] | None = None,
    a_lim: float | Sequence[float] | None = None,
    j_lim: float | None = None,
    tol_frac: float = 0.02,
    strict_jerk: bool = False,
    include_tt: bool = False,
    tt_t: float = 0.008,
    max_delta_deg: float = 2.0,
    stream_max_rad_s: float = 0.5,
    joint_offset_rad: Optional[Sequence[float]] = None,
    joint_signs: Optional[Sequence[float]] = None,
    adapter_id: Optional[str] = None,
) -> dict[str, Any]:
    """Combine L1 and optional L2 into one report."""
    l1 = check_timed_l1(
        traj,
        q_min=q_min,
        q_max=q_max,
        v_lim=v_lim,
        a_lim=a_lim,
        j_lim=j_lim,
        tol_frac=tol_frac,
        strict_jerk=strict_jerk,
    )
    layers: dict[str, Any] = {"L1": l1}
    faults = list(l1.get("faults") or [])
    warnings = list(l1.get("warnings") or [])

    l2 = None
    if include_tt:
        l2 = check_tt_l2(
            traj.samples,
            tt_t=tt_t,
            max_delta_deg=max_delta_deg,
            stream_max_rad_s=stream_max_rad_s,
            joint_offset_rad=joint_offset_rad,
            joint_signs=joint_signs,
        )
        layers["L2"] = l2
        faults.extend(l2.get("faults") or [])
        if traj.dt > 0 and abs(float(traj.dt) - float(tt_t)) > 1e-6:
            warnings.append(
                f"轨迹 dt={traj.dt:g}s 与 tt_t={tt_t:g}s 不一致；L2 按 tt_t 重采样"
            )

    ok = len(faults) == 0
    out: dict[str, Any] = {
        "ok": ok,
        "trajectory_executable_ok": ok,
        "adapter_id": adapter_id,
        "job_id": traj.job_id,
        "faults": faults,
        "n_faults": len(faults),
        "layers": layers,
        "peaks": dict(l1.get("peaks") or {}),
        "limits": dict(l1.get("limits") or {}),
        "warnings": warnings,
        "why": (
            "R3 可执行性：L1=名义 vel/acc/jerk/软限位；"
            "L2=ec616_tt 重采样 Δq/速率（可选）"
        ),
    }
    if l2 is not None:
        out["tt"] = {
            "tt_t": l2.get("tt_t"),
            "n_tt": l2.get("n_tt"),
            "peaks": l2.get("peaks"),
            "limits": l2.get("limits"),
            "ok": l2.get("ok"),
        }
        peaks = out["peaks"]
        peaks["tt_delta_max_deg"] = (l2.get("peaks") or {}).get("tt_delta_max_deg")
        peaks["tt_rate_max_rad_s"] = (l2.get("peaks") or {}).get("tt_rate_max_rad_s")
    return out
