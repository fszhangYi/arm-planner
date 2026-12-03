"""G11 dedicated joint-space excitation (multi-sine) with lab safety clamps."""

from __future__ import annotations

import math
from datetime import datetime, timezone
from typing import Any, Optional, Sequence

from arm_planner.types import TimedTrajectory, TrajectorySample

# Compact-travel defaults: raise ω / dual-tone / duration instead of large A.
# Peak travel ≈ A1*(1+_DUAL_AMP_RATIO); v/a caps use the dual-tone envelope.
_DEFAULT_V_MAX = 0.30  # rad/s
_DEFAULT_A_MAX = 0.48  # rad/s²
_DEFAULT_AMP = [0.14, 0.09, 0.09, 0.10, 0.08, 0.08]
_DEFAULT_OMEGA = [1.40, 1.30, 1.25, 1.55, 1.25, 1.70]
# Zero phase ⇒ q(0)=center when dual tone-2 uses φ=π (no approach needed).
_DEFAULT_PHASE = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
_MIN_AMP = [0.08, 0.05, 0.05, 0.06, 0.04, 0.04]

# Second incommensurate tone: richer OLS without enlarging joint travel.
_DUAL_AMP_RATIO = 0.20  # A2 / A1
_DUAL_OMEGA_RATIO = 1.55  # ω2 / ω1
_DUAL_PHASE_OFFSET = 1.05  # rad added to φ for tone-2

# Intensity ladder (weak→max). Keep in sync with recipes.js G11_INTENSITY.
# Differentiates by ω / duration / soft v·a headroom — NOT by huge A.
INTENSITY_LEVELS: tuple[str, ...] = ("weak", "medium", "strong", "max")
_INTENSITY_PRESETS: dict[str, dict[str, Any]] = {
    "weak": {
        "label": "弱",
        "description": "小行程慢扫+双频，首次摸底 / 近奇异时用",
        "amplitude_rad": [0.10, 0.07, 0.07, 0.08, 0.06, 0.06],
        "omega_rad_s": [1.15, 1.05, 1.00, 1.25, 1.05, 1.40],
        "v_max": 0.18,
        "a_max": 0.28,
        "duration_s": 6.0,
        "min_amp": [0.06, 0.04, 0.04, 0.04, 0.03, 0.03],
    },
    "medium": {
        "label": "中",
        "description": "紧凑行程实验室默认：双频 + 加长采样",
        "amplitude_rad": list(_DEFAULT_AMP),
        "omega_rad_s": [1.75, 1.65, 1.60, 1.90, 1.55, 2.05],
        "v_max": 0.42,
        "a_max": 0.75,
        "duration_s": 7.0,
        "min_amp": list(_MIN_AMP),
    },
    "strong": {
        "label": "强",
        "description": "推荐辨识：小行程+抬高 ω/双频/时长，改善 I 可辨性",
        # Keep A compact; raise ω (and a/v headroom) so I·A·ω² competes with friction.
        "amplitude_rad": [0.17, 0.13, 0.13, 0.12, 0.09, 0.09],
        "omega_rad_s": [2.20, 2.10, 2.05, 2.35, 2.00, 2.50],
        "v_max": 0.55,
        "a_max": 1.15,
        "duration_s": 9.0,
        "min_amp": [0.09, 0.07, 0.07, 0.07, 0.05, 0.05],
    },
    "max": {
        "label": "最强",
        "description": "同级行程加长采样；可执行封顶（不再靠大摆幅）",
        "amplitude_rad": [0.19, 0.12, 0.12, 0.13, 0.10, 0.10],
        "omega_rad_s": [2.40, 2.30, 2.25, 2.55, 2.20, 2.70],
        "v_max": 0.65,
        "a_max": 1.35,
        "duration_s": 10.0,
        "min_amp": [0.10, 0.07, 0.07, 0.07, 0.05, 0.05],
    },
}


def list_intensity_presets() -> dict[str, Any]:
    """Public catalog for UI / docs."""
    out: dict[str, Any] = {}
    for key in INTENSITY_LEVELS:
        p = _INTENSITY_PRESETS[key]
        out[key] = {
            "key": key,
            "label": p["label"],
            "description": p["description"],
            "amplitude_rad": list(p["amplitude_rad"]),
            "omega_rad_s": list(p["omega_rad_s"]),
            "v_max": float(p["v_max"]),
            "a_max": float(p["a_max"]),
            "duration_s": float(p["duration_s"]),
            "min_amp": list(p["min_amp"]),
        }
    return out


def resolve_intensity_preset(intensity: str | None) -> dict[str, Any] | None:
    """Return a deep-ish copy of the preset, or None for custom/empty."""
    key = str(intensity or "").strip().lower()
    if not key or key in ("custom", "none", "manual"):
        return None
    # Accept Chinese labels too.
    aliases = {
        "弱": "weak",
        "中": "medium",
        "强": "strong",
        "最强": "max",
        "med": "medium",
        "mid": "medium",
    }
    key = aliases.get(key, key)
    if key not in _INTENSITY_PRESETS:
        raise ValueError(
            f"未知激励强度 {intensity!r}；可选: {', '.join(INTENSITY_LEVELS)} 或 custom"
        )
    p = _INTENSITY_PRESETS[key]
    return {
        "key": key,
        "label": p["label"],
        "description": p["description"],
        "amplitude_rad": list(p["amplitude_rad"]),
        "omega_rad_s": list(p["omega_rad_s"]),
        "v_max": float(p["v_max"]),
        "a_max": float(p["a_max"]),
        "duration_s": float(p["duration_s"]),
        "min_amp": list(p["min_amp"]),
    }


def _utc_now_iso() -> str:
    return datetime.now(timezone.utc).replace(microsecond=0).isoformat().replace("+00:00", "Z")


def _as_list(value: float | Sequence[float], n: int, name: str) -> list[float]:
    if isinstance(value, (int, float)):
        return [float(value)] * n
    out = [float(x) for x in list(value)[:n]]
    if len(out) < n:
        raise ValueError(f"{name} 长度须为 1 或 {n}")
    return out


def _nudge_center_for_min_amp(
    center: list[float],
    amp: list[float],
    q_min: list[float],
    q_max: list[float],
    *,
    margin_rad: float,
    min_amp: float | Sequence[float] | None = None,
) -> list[str]:
    """Move center toward mid-range when near a limit so |A| can stay ≥ min_amp.

    Mutates ``center`` (and may raise tiny |amp| up to per-joint min). Returns warnings.
    """
    warnings: list[str] = []
    m = max(0.0, float(margin_rad))
    n = len(center)
    if min_amp is None:
        mins = list(_MIN_AMP[:n])
        while len(mins) < n:
            mins.append(_MIN_AMP[-1])
    elif isinstance(min_amp, (int, float)):
        mins = [float(min_amp)] * n
    else:
        mins = _as_list(min_amp, n, "min_amp")
    for j in range(n):
        lo = float(q_min[j]) + m
        hi = float(q_max[j]) - m
        if lo >= hi:
            continue
        amin = max(0.0, float(mins[j]))
        span = hi - lo
        max_room = 0.5 * span
        want = min(max(abs(float(amp[j])), amin), max_room)
        if want < 1e-9:
            continue
        c = float(center[j])
        c = min(max(c, lo), hi)
        room = min(c - lo, hi - c)
        if room + 1e-9 >= want:
            center[j] = c
            if abs(float(amp[j])) + 1e-12 < want:
                amp[j] = want if float(amp[j]) >= 0 else -want
                warnings.append(f"J{j} 幅值抬到 {want:.3f}（最低可辨识激励）")
            continue
        mid = 0.5 * (lo + hi)
        # Keep |A|=want feasible: center ∈ [lo+want, hi-want]
        c_new = lo + want if c < mid else hi - want
        c_new = min(max(c_new, lo + want), hi - want)
        warnings.append(
            f"J{j} 中心 {c:.3f}→{c_new:.3f}（远离限位，保留幅值≥{want:.3f}）"
        )
        center[j] = c_new
        if abs(float(amp[j])) + 1e-12 < want:
            amp[j] = want if float(amp[j]) >= 0 else -want
            warnings.append(f"J{j} 幅值抬到 {want:.3f}（最低可辨识激励）")
    return warnings


def _clamp_amp_to_limits(
    center: list[float],
    amp: list[float],
    q_min: list[float],
    q_max: list[float],
    *,
    margin_rad: float,
) -> tuple[list[float], list[str]]:
    """Shrink |A| so center±A stays inside [q_min+margin, q_max-margin]."""
    warnings: list[str] = []
    out: list[float] = []
    m = max(0.0, float(margin_rad))
    for j, (c, a) in enumerate(zip(center, amp)):
        lo = float(q_min[j]) + m
        hi = float(q_max[j]) - m
        if lo >= hi:
            out.append(0.0)
            warnings.append(f"J{j} 限位余量不足，幅值置 0")
            continue
        c_clamped = min(max(c, lo), hi)
        room = min(c_clamped - lo, hi - c_clamped)
        a_abs = abs(float(a))
        if a_abs > room:
            warnings.append(f"J{j} 幅值 {a_abs:.3f}→{room:.3f}（限位+margin）")
            a_abs = room
        out.append(a_abs if a >= 0 else -a_abs)
        center[j] = c_clamped
    return out, warnings


def _dual_envelope_factors(
    amp_ratio: float = _DUAL_AMP_RATIO,
    omega_ratio: float = _DUAL_OMEGA_RATIO,
) -> tuple[float, float, float]:
    """Return (travel_scale, vel_factor, acc_factor) for A1·sin + A2·sin(rω)."""
    ra = max(0.0, float(amp_ratio))
    rw = max(1.0, float(omega_ratio))
    return 1.0 + ra, 1.0 + ra * rw, 1.0 + ra * (rw**2)


def _cap_omega_for_va(
    amp: list[float],
    omega: list[float],
    *,
    v_max: list[float],
    a_max: list[float],
    dual_amp_ratio: float = _DUAL_AMP_RATIO,
    dual_omega_ratio: float = _DUAL_OMEGA_RATIO,
) -> tuple[list[float], list[str]]:
    """Ensure dual-tone peak |qd|/|qdd| stay under v_max/a_max by shrinking ω1."""
    warnings: list[str] = []
    out: list[float] = []
    _travel, fv, fa = _dual_envelope_factors(dual_amp_ratio, dual_omega_ratio)
    for j, (a, w) in enumerate(zip(amp, omega)):
        aa = abs(float(a))
        ww = abs(float(w))
        if aa < 1e-9 or ww < 1e-9:
            out.append(0.0)
            continue
        w_v = float(v_max[j]) / max(aa * fv, 1e-12)
        w_a = math.sqrt(max(1e-12, float(a_max[j]) / max(aa * fa, 1e-12)))
        w_cap = min(w_v, w_a)
        if ww > w_cap:
            warnings.append(f"J{j} ω {ww:.3f}→{w_cap:.3f}（双频 v/a 封顶）")
            ww = w_cap
        out.append(ww)
    return out, warnings


def build_multisine_excitation(
    *,
    n_joints: int = 6,
    center_q: Sequence[float],
    q_min: Sequence[float],
    q_max: Sequence[float],
    duration_s: float = 5.0,
    dt: float = 0.02,
    amplitude_rad: float | Sequence[float] | None = None,
    omega_rad_s: float | Sequence[float] | None = None,
    phase_rad: float | Sequence[float] | None = None,
    v_max: float | Sequence[float] | None = None,
    a_max: float | Sequence[float] | None = None,
    limit_margin_deg: float = 5.0,
    include_approach: bool = False,
    approach_from: Optional[Sequence[float]] = None,
    approach_duration_s: float = 1.5,
    include_return: bool = False,
    return_duration_s: float = 1.5,
    intensity: str | None = None,
    job_id: str = "g11_excitation",
) -> dict[str, Any]:
    """Build a timed multi-sine excitation around center_q.

    Default design: current pose IS the start (center); no approach lerp;
    no return lerp — duration is nudged so the end lands near the start.
    Optional approach/return remain available for lab scripts that still want them.

    Safety (generation-time):
      1) joint limit margin — A shrunk so center±A ⊂ [qmin+m, qmax-m]
      2) v/a caps — ω shrunk so |A|ω≤v_max and |A|ω²≤a_max
      3) optional slow linear approach from approach_from → first excite sample
      4) optional return, else duration search so end ≈ start
    Collision / TT max_delta / R2 pull gates are enforced outside this builder.

    ``intensity`` (weak/medium/strong/max) fills amp/ω/v/a/duration when set;
    pass ``custom``/None to keep explicit field values.
    """
    nj = int(n_joints)
    if nj < 1:
        raise ValueError("n_joints invalid")
    center = [float(x) for x in list(center_q)[:nj]]
    if len(center) < nj:
        raise ValueError("center_q 长度不足")
    qmin = [float(x) for x in list(q_min)[:nj]]
    qmax = [float(x) for x in list(q_max)[:nj]]
    if len(qmin) < nj or len(qmax) < nj:
        raise ValueError("q_min/q_max 长度不足")

    preset = resolve_intensity_preset(intensity)
    min_amp_req: list[float] | Sequence[float] = _MIN_AMP
    intensity_key = "custom"
    if preset is not None:
        intensity_key = str(preset["key"])
        # Preset is authoritative for the ladder knobs (UI may also echo them).
        amplitude_rad = list(preset["amplitude_rad"])
        omega_rad_s = list(preset["omega_rad_s"])
        v_max = float(preset["v_max"])
        a_max = float(preset["a_max"])
        duration_s = float(preset["duration_s"])
        min_amp_req = list(preset["min_amp"])

    if amplitude_rad is None:
        amp = list(_DEFAULT_AMP[:nj])
        while len(amp) < nj:
            amp.append(_DEFAULT_AMP[-1])
    else:
        amp = _as_list(amplitude_rad, nj, "amplitude_rad")
    if omega_rad_s is None:
        omega = list(_DEFAULT_OMEGA[:nj])
        while len(omega) < nj:
            omega.append(_DEFAULT_OMEGA[-1])
    else:
        omega = _as_list(omega_rad_s, nj, "omega_rad_s")
    if phase_rad is None:
        phase = list(_DEFAULT_PHASE[:nj])
        while len(phase) < nj:
            phase.append(0.0)
    else:
        phase = _as_list(phase_rad, nj, "phase_rad")

    if v_max is None:
        v_max = _DEFAULT_V_MAX
    if a_max is None:
        a_max = _DEFAULT_A_MAX
    vmax = _as_list(v_max, nj, "v_max")
    amax = _as_list(a_max, nj, "a_max")
    margin = math.radians(max(0.0, float(limit_margin_deg)))
    duration_s = min(30.0, max(1.0, float(duration_s)))
    dt = min(0.05, max(0.004, float(dt)))

    safety_warnings: list[str] = []
    if preset is not None:
        safety_warnings.append(
            f"激励强度={preset['label']}({intensity_key})：{preset['description']}"
        )
    travel_scale, _fv, _fa = _dual_envelope_factors()
    # Limit / min-amp work on peak travel A1+A2, then recover A1.
    amp_travel = [float(a) * travel_scale for a in amp]
    min_amp_travel = [float(m) * travel_scale for m in min_amp_req]
    # Near-limit centers (esp. J0 on EC616) used to crush amplitude → unidentifiable.
    safety_warnings.extend(
        _nudge_center_for_min_amp(
            center,
            amp_travel,
            qmin,
            qmax,
            margin_rad=margin,
            min_amp=min_amp_travel,
        )
    )
    amp_travel, w1 = _clamp_amp_to_limits(
        center, amp_travel, qmin, qmax, margin_rad=margin
    )
    safety_warnings.extend(w1)
    amp = [a / travel_scale for a in amp_travel]
    omega, w2 = _cap_omega_for_va(amp, omega, v_max=vmax, a_max=amax)
    safety_warnings.extend(w2)
    safety_warnings.append(
        f"双频激励 A2/A1={_DUAL_AMP_RATIO:.2f} ω2/ω1={_DUAL_OMEGA_RATIO:.2f}"
        f"（行程≈{travel_scale:.2f}×A1）"
    )

    if all(abs(a) < 1e-6 for a in amp):
        raise ValueError("激励幅值全部为 0：限位过紧或 margin 过大")

    samples: list[TrajectorySample] = []
    approach_n = 0
    return_n = 0
    use_approach = bool(include_approach and approach_from is not None)
    amp2 = [float(a) * _DUAL_AMP_RATIO for a in amp]
    omega2 = [float(w) * _DUAL_OMEGA_RATIO for w in omega]
    # No-approach: force sin(φ)=0 at t=0 so current pose (center) is the first sample.
    if not use_approach:
        phase = [0.0] * nj
        phase2 = [math.pi] * nj
    else:
        phase2 = [
            float(ph) + _DUAL_PHASE_OFFSET + 0.17 * j for j, ph in enumerate(phase)
        ]

    def _dual_q_qd_qdd(t_loc: float) -> tuple[list[float], list[float], list[float]]:
        q_out: list[float] = []
        qd_out: list[float] = []
        qdd_out: list[float] = []
        for j in range(nj):
            a1 = amp[j]
            w1 = omega[j]
            ph1 = phase[j]
            a2 = amp2[j]
            w2j = omega2[j]
            ph2 = phase2[j]
            s1 = math.sin(w1 * t_loc + ph1)
            c1 = math.cos(w1 * t_loc + ph1)
            s2 = math.sin(w2j * t_loc + ph2)
            c2 = math.cos(w2j * t_loc + ph2)
            q_out.append(center[j] + a1 * s1 + a2 * s2)
            qd_out.append(a1 * w1 * c1 + a2 * w2j * c2)
            qdd_out.append(-a1 * (w1**2) * s1 - a2 * (w2j**2) * s2)
        return q_out, qd_out, qdd_out

    # Prefer duration that ends near center when there is no return lerp.
    if not include_return:
        def _end_dist(T: float) -> float:
            q_e, _, _ = _dual_q_qd_qdd(T)
            return max(abs(q_e[j] - center[j]) for j in range(nj))

        T0 = float(duration_s)
        best_T, best_e = T0, _end_dist(T0)
        w_pos = [w for w in omega + omega2 if w > 1e-6]
        # Search up to ~2 slowest periods so dual-tone can nearly close.
        period = (2.0 * math.pi / min(w_pos)) if w_pos else 1.0
        n_search = max(1, int(math.ceil(2.0 * period / dt)))
        for k in range(1, n_search + 1):
            T = T0 + k * dt
            if T > 30.0:
                break
            e = _end_dist(T)
            if e < best_e - 1e-9:
                best_e, best_T = e, T
        if best_T > T0 + 0.5 * dt:
            safety_warnings.append(
                f"无回程：时长 {T0:.2f}→{best_T:.2f}s，终点贴近起点"
                f"（max|Δq|={best_e:.4f} rad）"
            )
        else:
            safety_warnings.append(
                f"无回程：终点贴近起点（max|Δq|={best_e:.4f} rad）"
            )
        duration_s = best_T

    # First excite pose at sine t=0 — equals center when phases are zeroed.
    q_excite0, _, _ = _dual_q_qd_qdd(0.0)
    q_start: list[float]
    if use_approach:
        q_start = [float(x) for x in list(approach_from)[:nj]]
        if len(q_start) < nj:
            raise ValueError("approach_from 长度不足")
        q0 = q_start
        q1 = list(q_excite0)
        ap_dur = max(dt * 2, float(approach_duration_s))
        # Cap approach speed by vmax
        peak = max(abs(q1[j] - q0[j]) for j in range(nj))
        vmin = min(vmax) if vmax else _DEFAULT_V_MAX
        need = peak / max(vmin * 0.8, 1e-3)
        ap_dur = max(ap_dur, need)
        ap_n = max(2, int(math.ceil(ap_dur / dt)))
        for i in range(ap_n):
            alpha = i / (ap_n - 1) if ap_n > 1 else 1.0
            t = alpha * ap_dur
            q = [q0[j] + (q1[j] - q0[j]) * alpha for j in range(nj)]
            if i == 0:
                qd = [0.0] * nj
                qdd = [0.0] * nj
            else:
                qd = [(q1[j] - q0[j]) / ap_dur for j in range(nj)]
                qdd = [0.0] * nj
            samples.append(TrajectorySample(t=t, q=q, qd=qd, qdd=qdd))
        approach_n = ap_n
        t_offset = ap_dur
    else:
        # Current pose = center = start (no approach segment).
        q_start = list(center)
        t_offset = 0.0
        safety_warnings.append("无接近段：当前位置(=center)即激励起点")

    n_ex = max(12, int(math.ceil(duration_s / dt)) + 1)
    for i in range(n_ex):
        t_loc = i * dt
        if t_loc > duration_s:
            t_loc = duration_s
        q, qd, qdd = _dual_q_qd_qdd(t_loc)
        samples.append(
            TrajectorySample(t=t_offset + t_loc, q=q, qd=qd, qdd=qdd)
        )
        if t_loc >= duration_s - 1e-12:
            break

    # Optional return lerp (off by default — prefer end-near-start via duration).
    if include_return and samples:
        q_end = [float(x) for x in samples[-1].q]
        qd_end = [float(x) for x in samples[-1].qd]
        ret_peak = max(abs(q_end[j] - q_start[j]) for j in range(nj))
        if ret_peak > 1e-6:
            ret_dur = max(dt * 2, float(return_duration_s))
            vmin = min(vmax) if vmax else _DEFAULT_V_MAX
            ret_dur = max(ret_dur, ret_peak / max(vmin * 0.8, 1e-3))
            ret_n = max(2, int(math.ceil(ret_dur / dt)))
            # Blend velocity over the first ~0.25s so FD |qdd| at the junction
            # does not spike and poison OLS.
            blend_n = max(2, min(ret_n - 1, int(math.ceil(0.25 / dt))))
            t_ret0 = float(samples[-1].t)
            qd_cruise = [(q_start[j] - q_end[j]) / ret_dur for j in range(nj)]
            for i in range(1, ret_n):  # skip duplicate of last excite sample
                alpha = i / (ret_n - 1) if ret_n > 1 else 1.0
                t = t_ret0 + alpha * ret_dur
                q = [q_end[j] + (q_start[j] - q_end[j]) * alpha for j in range(nj)]
                if i >= ret_n - 1:
                    qd = [0.0] * nj
                    qdd = [0.0] * nj
                    q = list(q_start)
                elif i <= blend_n:
                    b = i / float(blend_n)
                    qd = [
                        qd_end[j] + (qd_cruise[j] - qd_end[j]) * b for j in range(nj)
                    ]
                    qdd = [
                        (qd_cruise[j] - qd_end[j]) / max(blend_n * dt, 1e-6)
                        for j in range(nj)
                    ]
                else:
                    qd = list(qd_cruise)
                    qdd = [0.0] * nj
                samples.append(TrajectorySample(t=t, q=q, qd=qd, qdd=qdd))
            return_n = ret_n - 1
            safety_warnings.append(
                "已附加回起点段，终点=起点"
                + ("（approach_from）" if use_approach else "（激励首姿）")
            )

    # Soft clamp samples into limits (numerical safety net)
    for s in samples:
        for j in range(nj):
            lo = qmin[j] + margin
            hi = qmax[j] - margin
            if s.q[j] < lo:
                s.q[j] = lo
                safety_warnings.append(f"采样钳位 J{j}→lo")
            elif s.q[j] > hi:
                s.q[j] = hi
                safety_warnings.append(f"采样钳位 J{j}→hi")

    # Dedupe warnings
    uniq: list[str] = []
    seen: set[str] = set()
    for w in safety_warnings:
        if w not in seen:
            seen.add(w)
            uniq.append(w)

    duration = float(samples[-1].t) if samples else 0.0
    traj = TimedTrajectory(
        job_id=job_id,
        method="g11_multisine",
        dt=dt,
        duration=duration,
        n_samples=len(samples),
        v_max=list(vmax),
        a_max=list(amax),
        path_waypoints=len(samples),
        densified_waypoints=len(samples),
        samples=samples,
        created_at=_utc_now_iso(),
        warnings=list(uniq),
        speed_scale=1.0,
        j_max=0.0,
        continuity="excitation",
    )

    peak_v = [0.0] * nj
    peak_a = [0.0] * nj
    excite_slice = samples[approach_n : len(samples) - return_n]
    for s in excite_slice:
        for j in range(nj):
            peak_v[j] = max(peak_v[j], abs(s.qd[j]))
            peak_a[j] = max(peak_a[j], abs(s.qdd[j]))

    return {
        "ok": True,
        "kind": "multisine",
        "trajectory": traj,
        "center_q": list(center),
        "start_q": list(q_start),
        "end_q": list(samples[-1].q) if samples else list(q_start),
        "amplitude_rad": list(amp),
        "omega_rad_s": list(omega),
        "phase_rad": list(phase),
        "dual_tone": {
            "amp_ratio": _DUAL_AMP_RATIO,
            "omega_ratio": _DUAL_OMEGA_RATIO,
            "phase_offset": _DUAL_PHASE_OFFSET,
            "amplitude2_rad": list(amp2),
            "omega2_rad_s": list(omega2),
            "phase2_rad": list(phase2),
        },
        "duration_s": duration_s,
        "dt": dt,
        "intensity": intensity_key,
        "intensity_preset": (
            {
                "key": preset["key"],
                "label": preset["label"],
                "description": preset["description"],
            }
            if preset is not None
            else None
        ),
        "n_approach_samples": approach_n,
        "n_excite_samples": len(samples) - approach_n - return_n,
        "n_return_samples": return_n,
        "peak_abs_qd": peak_v,
        "peak_abs_qdd": peak_a,
        "limit_margin_deg": float(limit_margin_deg),
        "v_max": list(vmax),
        "a_max": list(amax),
        "safety": {
            "joint_limit_margin_deg": float(limit_margin_deg),
            "v_max": list(vmax),
            "a_max": list(amax),
            "intensity": intensity_key,
            "amplitude_clamped": bool(w1),
            "omega_capped": bool(w2),
            "include_approach": bool(use_approach),
            "include_return": bool(include_return and return_n > 0),
            "end_near_start_rad": (
                max(
                    abs(float(samples[-1].q[j]) - float(q_start[j]))
                    for j in range(nj)
                )
                if samples
                else 0.0
            ),
            "end_equals_start": bool(
                samples
                and all(
                    abs(float(samples[-1].q[j]) - float(q_start[j])) < 1e-9
                    for j in range(nj)
                )
            ),
            "warnings": uniq,
            "layers": [
                "gen: intensity ladder weak→max (optional)",
                "gen: compact A1 + dual-tone A2 (richer OLS, small travel)",
                "gen: center+/- (A1+A2) inside joint limits minus margin",
                "gen: dual-tone peak |qd|/|qdd| under v_max/a_max",
                "gen: default no approach/return; center=start; duration→end≈start",
                "svc: trajectory collision verify (optional hard fail)",
                "export: max_delta_deg / stream_max_rad_s",
                "pull: R2 soft-limit / tracking / estop",
            ],
        },
    }
