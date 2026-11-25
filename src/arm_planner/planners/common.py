from __future__ import annotations

from typing import Optional, Sequence

import numpy as np

from arm_planner.scene.collision import CollisionChecker


def sample_uniform(q_min: np.ndarray, q_max: np.ndarray, rng: np.random.Generator) -> np.ndarray:
    return rng.uniform(q_min, q_max)


def sample_local(
    center: np.ndarray,
    q_min: np.ndarray,
    q_max: np.ndarray,
    span: np.ndarray,
    rng: np.random.Generator,
) -> np.ndarray:
    lo = np.maximum(q_min, center - span)
    hi = np.minimum(q_max, center + span)
    # Degenerate axes: fall back to full range.
    bad = hi <= lo
    lo = np.where(bad, q_min, lo)
    hi = np.where(bad, q_max, hi)
    return rng.uniform(lo, hi)


def steer(q_from: np.ndarray, q_to: np.ndarray, step: float) -> np.ndarray:
    delta = q_to - q_from
    dist = float(np.linalg.norm(delta))
    if dist <= step or dist < 1e-12:
        return q_to.copy()
    return q_from + delta * (step / dist)


def nearest(nodes: Sequence[np.ndarray], q: np.ndarray) -> int:
    if not nodes:
        return 0
    if len(nodes) == 1:
        return 0
    # Vectorized L2 nearest — dominant cost once the tree grows.
    mat = np.asarray(nodes, dtype=float)
    q_a = np.asarray(q, dtype=float).reshape(1, -1)
    d2 = np.sum((mat - q_a) ** 2, axis=1)
    return int(np.argmin(d2))


def goal_sampled(
    goal: np.ndarray,
    q_min: np.ndarray,
    q_max: np.ndarray,
    bias: float,
    rng: np.random.Generator,
    start: Optional[np.ndarray] = None,
) -> np.ndarray:
    """Sample with goal bias; prefer a local box around start/goal on large ranges."""
    u = rng.random()
    if u < bias:
        return goal.copy()
    if start is not None and u < bias + 0.55:
        # Local sampling around the start–goal corridor (helps huge joint limits).
        mid = 0.5 * (np.asarray(start, dtype=float) + goal)
        span = np.maximum(np.abs(goal - start) * 1.5, 0.75)
        span = np.minimum(span, q_max - q_min)
        return sample_local(mid, q_min, q_max, span, rng)
    return sample_uniform(q_min, q_max, rng)


def segment_valid(
    checker: CollisionChecker,
    a: np.ndarray,
    b: np.ndarray,
    resolution: float,
) -> bool:
    return checker.is_segment_valid(a, b, resolution)


def path_length(path: Sequence[np.ndarray]) -> float:
    if len(path) < 2:
        return 0.0
    total = 0.0
    for i in range(1, len(path)):
        total += float(np.linalg.norm(path[i] - path[i - 1]))
    return total


def within_goal(q: np.ndarray, goal: np.ndarray, tol: float) -> bool:
    return float(np.linalg.norm(q - goal)) <= tol


def reconstruct_path(nodes: list[np.ndarray], parents: list[int], end_idx: int) -> list[np.ndarray]:
    path: list[np.ndarray] = []
    i = end_idx
    while i >= 0:
        path.append(nodes[i].copy())
        i = parents[i]
    path.reverse()
    return path


def shortcut_path(  # noqa: C901 — greedy geometric shortcut
    checker: CollisionChecker,
    path: Sequence[np.ndarray],
    resolution: float,
    rng: Optional[np.random.Generator] = None,
    rounds: int = 40,
) -> list[np.ndarray]:
    """Greedy path shortening: try to skip intermediate waypoints when the segment is free."""
    pts = [np.asarray(p, dtype=float).reshape(-1).copy() for p in path]
    if len(pts) <= 2:
        return pts
    rng = rng or np.random.default_rng(0)
    for _ in range(max(1, int(rounds))):
        if len(pts) <= 2:
            break
        i = int(rng.integers(0, len(pts) - 1))
        j = int(rng.integers(i + 1, len(pts)))
        if j <= i + 1:
            continue
        if segment_valid(checker, pts[i], pts[j], resolution):
            pts = pts[: i + 1] + pts[j:]
    # Forward prune: keep advancing the farthest visible waypoint.
    out = [pts[0]]
    a = 0
    while a < len(pts) - 1:
        farthest = a + 1
        for b in range(len(pts) - 1, a + 1, -1):
            if segment_valid(checker, pts[a], pts[b], resolution):
                farthest = b
                break
        out.append(pts[farthest])
        a = farthest
    return out