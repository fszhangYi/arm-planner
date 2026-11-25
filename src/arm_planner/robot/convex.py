"""Convex hull helpers for collision meshes (scipy)."""
from __future__ import annotations

import numpy as np

_HAS_SCIPY = False
try:
    from scipy.spatial import ConvexHull  # type: ignore

    _HAS_SCIPY = True
except Exception:  # noqa: BLE001
    ConvexHull = None  # type: ignore


def convex_hull_vertices(vertices: np.ndarray, *, max_points: int = 128) -> np.ndarray:
    """
    Return vertices of the convex hull (downsampled).

    Falls back to AABB 8 corners if scipy is unavailable or hull fails.
    """
    v = np.asarray(vertices, dtype=float).reshape(-1, 3)
    if v.shape[0] == 0:
        return np.zeros((0, 3), dtype=float)
    if v.shape[0] == 1:
        return v.copy()

    if _HAS_SCIPY and v.shape[0] >= 4:
        try:
            # Pre-downsample for huge meshes before hull
            src = v
            if src.shape[0] > 4000:
                idx = np.linspace(0, src.shape[0] - 1, 4000).astype(int)
                src = src[idx]
            hull = ConvexHull(src)
            hv = src[hull.vertices]
            if hv.shape[0] > max_points:
                idx = np.linspace(0, hv.shape[0] - 1, max_points).astype(int)
                hv = hv[idx]
            return np.ascontiguousarray(hv, dtype=float)
        except Exception:
            pass

    lo = v.min(axis=0)
    hi = v.max(axis=0)
    corners = np.array(
        [[x, y, z] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])],
        dtype=float,
    )
    return corners


def transform_points(points: np.ndarray, T: np.ndarray) -> np.ndarray:
    R = T[:3, :3]
    t = T[:3, 3]
    return (np.asarray(points, dtype=float) @ R.T) + t
