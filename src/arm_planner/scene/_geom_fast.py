"""Optional Numba-accelerated geometry kernels (exact semantics, fallback in collision.py)."""
from __future__ import annotations

import numpy as np

_HAS_NUMBA = False
try:
    from numba import njit

    @njit(cache=True)
    def segment_aabb_dist2_nb(
        p0: np.ndarray, p1: np.ndarray, c: np.ndarray, half: np.ndarray
    ) -> float:
        direction = p1 - p0
        t_enter = 0.0
        t_exit = 1.0
        hit = True
        for i in range(3):
            di = direction[i]
            if abs(di) < 1e-15:
                if p0[i] < c[i] - half[i] or p0[i] > c[i] + half[i]:
                    hit = False
                    break
            else:
                inv = 1.0 / di
                t1 = ((c[i] - half[i]) - p0[i]) * inv
                t2 = ((c[i] + half[i]) - p0[i]) * inv
                lo = t1 if t1 <= t2 else t2
                hi = t2 if t1 <= t2 else t1
                if lo > t_enter:
                    t_enter = lo
                if hi < t_exit:
                    t_exit = hi
                if t_enter > t_exit:
                    hit = False
                    break
        if hit and t_enter <= t_exit:
            return 0.0
        delta = p1 - p0
        lo = 0.0
        hi = 1.0
        for _ in range(40):
            m1 = lo + (hi - lo) / 3.0
            m2 = hi - (hi - lo) / 3.0
            p = p0 + m1 * delta
            d0 = abs(p[0] - c[0]) - half[0]
            d1 = abs(p[1] - c[1]) - half[1]
            d2 = abs(p[2] - c[2]) - half[2]
            if d0 < 0.0:
                d0 = 0.0
            if d1 < 0.0:
                d1 = 0.0
            if d2 < 0.0:
                d2 = 0.0
            f1 = d0 * d0 + d1 * d1 + d2 * d2
            p = p0 + m2 * delta
            d0 = abs(p[0] - c[0]) - half[0]
            d1 = abs(p[1] - c[1]) - half[1]
            d2 = abs(p[2] - c[2]) - half[2]
            if d0 < 0.0:
                d0 = 0.0
            if d1 < 0.0:
                d1 = 0.0
            if d2 < 0.0:
                d2 = 0.0
            f2 = d0 * d0 + d1 * d1 + d2 * d2
            if f1 < f2:
                hi = m2
            else:
                lo = m1
        t = 0.5 * (lo + hi)
        p = p0 + t * delta
        d0 = abs(p[0] - c[0]) - half[0]
        d1 = abs(p[1] - c[1]) - half[1]
        d2 = abs(p[2] - c[2]) - half[2]
        if d0 < 0.0:
            d0 = 0.0
        if d1 < 0.0:
            d1 = 0.0
        if d2 < 0.0:
            d2 = 0.0
        return d0 * d0 + d1 * d1 + d2 * d2

    # Warmup / compile at import (best-effort).
    _p = np.zeros(3)
    _h = np.ones(3) * 0.1
    segment_aabb_dist2_nb(_p, _p + 0.1, _p, _h)
    _HAS_NUMBA = True
except Exception:  # noqa: BLE001 — optional accel
    segment_aabb_dist2_nb = None  # type: ignore[assignment]
    _HAS_NUMBA = False
