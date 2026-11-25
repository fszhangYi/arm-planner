from __future__ import annotations

from typing import TYPE_CHECKING, Any, Optional

import numpy as np

from arm_planner.types import Obstacle, SceneState
from arm_planner.scene._geom_fast import _HAS_NUMBA, segment_aabb_dist2_nb

if TYPE_CHECKING:
    from arm_planner.robot.base import RobotModel


def _sphere_hits_aabb(
    center: np.ndarray,
    radius: float,
    box_center: np.ndarray,
    box_size: np.ndarray,
) -> bool:
    half = 0.5 * np.asarray(box_size, dtype=float)
    delta = np.asarray(center, dtype=float) - np.asarray(box_center, dtype=float)
    closest = np.clip(delta, -half, half)
    return float(np.linalg.norm(delta - closest)) < float(radius)


def _point_aabb_dist2(p: np.ndarray, center: np.ndarray, half: np.ndarray) -> float:
    d = np.abs(np.asarray(p, dtype=float) - center) - half
    d = np.maximum(d, 0.0)
    return float(d @ d)


def _segment_intersects_aabb(
    p0: np.ndarray, p1: np.ndarray, center: np.ndarray, half: np.ndarray
) -> bool:
    """Slab test: true if segment intersects solid AABB."""
    bmin = center - half
    bmax = center + half
    direction = p1 - p0
    t_enter = 0.0
    t_exit = 1.0
    for i in range(3):
        if abs(float(direction[i])) < 1e-15:
            if p0[i] < bmin[i] or p0[i] > bmax[i]:
                return False
            continue
        inv = 1.0 / float(direction[i])
        t1 = (float(bmin[i]) - float(p0[i])) * inv
        t2 = (float(bmax[i]) - float(p0[i])) * inv
        lo, hi = (t1, t2) if t1 <= t2 else (t2, t1)
        t_enter = max(t_enter, lo)
        t_exit = min(t_exit, hi)
        if t_enter > t_exit:
            return False
    return True


def _segment_aabb_dist2(
    p0: np.ndarray,
    p1: np.ndarray,
    box_center: np.ndarray,
    box_size: np.ndarray,
) -> float:
    """
    Squared distance between a segment and a world-aligned AABB.

    Exact intersection via slabs; otherwise minimize convex point–AABB dist²
    on t∈[0,1] by ternary search (no sample-count cap / no false free from undersampling).
    """
    half = 0.5 * np.asarray(box_size, dtype=float)
    c = np.asarray(box_center, dtype=float)
    p0 = np.asarray(p0, dtype=float)
    p1 = np.asarray(p1, dtype=float)
    if _HAS_NUMBA and segment_aabb_dist2_nb is not None:
        return float(segment_aabb_dist2_nb(p0, p1, c, half))
    if _segment_intersects_aabb(p0, p1, c, half):
        return 0.0
    delta = p1 - p0

    def f(t: float) -> float:
        return _point_aabb_dist2(p0 + t * delta, c, half)

    lo, hi = 0.0, 1.0
    for _ in range(40):
        m1 = lo + (hi - lo) / 3.0
        m2 = hi - (hi - lo) / 3.0
        if f(m1) < f(m2):
            hi = m2
        else:
            lo = m1
    return f(0.5 * (lo + hi))


def _capsule_outer_aabb(p0: np.ndarray, p1: np.ndarray, radius: float) -> tuple[np.ndarray, np.ndarray]:
    """Center + half-extents of AABB covering the capsule (exact outer bound)."""
    p0 = np.asarray(p0, dtype=float)
    p1 = np.asarray(p1, dtype=float)
    lo = np.minimum(p0, p1) - radius
    hi = np.maximum(p0, p1) + radius
    return 0.5 * (lo + hi), 0.5 * (hi - lo)


def _capsule_hits_obstacle(p0: np.ndarray, p1: np.ndarray, radius: float, obs: Obstacle) -> bool:
    oc = np.asarray(obs.pose.xyz, dtype=float)
    if obs.type == "sphere":
        orad = float(obs.radius or 0.05)
        # Exact broadphase: capsule outer AABB vs sphere AABB.
        cap_c, cap_h = _capsule_outer_aabb(p0, p1, radius)
        if not _aabb_overlap(cap_c, cap_h, oc, np.full(3, orad)):
            return False
        v = p1 - p0
        L2 = float(np.dot(v, v))
        if L2 < 1e-12:
            d = float(np.linalg.norm(oc - p0))
        else:
            t = float(np.clip(np.dot(oc - p0, v) / L2, 0.0, 1.0))
            d = float(np.linalg.norm(oc - (p0 + t * v)))
        return d < (orad + radius)
    if obs.type == "aabb":
        size = np.asarray(obs.size or [0.1, 0.1, 0.1], dtype=float)
        box_half = 0.5 * size
        cap_c, cap_h = _capsule_outer_aabb(p0, p1, radius)
        # Exact reject: disjoint outer AABBs ⇒ capsule cannot hit box.
        if not _aabb_overlap(cap_c, cap_h, oc, box_half):
            return False
        return _segment_aabb_dist2(p0, p1, oc, size) < (radius * radius)
    orad = float(obs.radius or 0.05)
    return float(np.linalg.norm(oc - 0.5 * (p0 + p1))) < (orad + radius)


def _obb_corners(center: np.ndarray, axes: np.ndarray, half: np.ndarray) -> np.ndarray:
    corners = []
    for sx in (-1.0, 1.0):
        for sy in (-1.0, 1.0):
            for sz in (-1.0, 1.0):
                local = np.array([sx * half[0], sy * half[1], sz * half[2]], dtype=float)
                corners.append(center + axes @ local)
    return np.asarray(corners, dtype=float)


def _intervals_overlap(a_min: float, a_max: float, b_min: float, b_max: float) -> bool:
    return not (a_max < b_min or b_max < a_min)


def _obb_world_aabb_half(axes: np.ndarray, half: np.ndarray) -> np.ndarray:
    """Half-extents of the axis-aligned bounding box of an OBB (exact)."""
    return np.abs(axes) @ np.asarray(half, dtype=float)


def _aabb_overlap(
    c0: np.ndarray, h0: np.ndarray, c1: np.ndarray, h1: np.ndarray
) -> bool:
    d = np.abs(np.asarray(c0, dtype=float) - np.asarray(c1, dtype=float))
    return bool(np.all(d <= (np.asarray(h0, dtype=float) + np.asarray(h1, dtype=float))))


def _obb_hits_aabb(
    center: np.ndarray,
    axes: np.ndarray,
    half: np.ndarray,
    box_center: np.ndarray,
    box_size: np.ndarray,
) -> bool:
    """SAT between oriented box and world AABB."""
    box_half = 0.5 * np.asarray(box_size, dtype=float)
    # Exact broadphase: disjoint AABBs ⇒ OBB cannot hit AABB (no false free).
    if not _aabb_overlap(center, _obb_world_aabb_half(axes, half), box_center, box_half):
        return False
    # AABB axes = identity.
    a_axes = axes
    b_axes = np.eye(3)
    # 15 axes: 3+3+9
    test_axes = [a_axes[:, i] for i in range(3)] + [b_axes[:, i] for i in range(3)]
    for i in range(3):
        for j in range(3):
            cross = np.cross(a_axes[:, i], b_axes[:, j])
            n = float(np.linalg.norm(cross))
            if n > 1e-9:
                test_axes.append(cross / n)

    a_corners = _obb_corners(center, axes, half)
    b_min = box_center - box_half
    b_max = box_center + box_half
    b_corners = np.array(
        [
            [b_min[0], b_min[1], b_min[2]],
            [b_min[0], b_min[1], b_max[2]],
            [b_min[0], b_max[1], b_min[2]],
            [b_min[0], b_max[1], b_max[2]],
            [b_max[0], b_min[1], b_min[2]],
            [b_max[0], b_min[1], b_max[2]],
            [b_max[0], b_max[1], b_min[2]],
            [b_max[0], b_max[1], b_max[2]],
        ],
        dtype=float,
    )

    for axis in test_axes:
        pa = a_corners @ axis
        pb = b_corners @ axis
        if not _intervals_overlap(float(pa.min()), float(pa.max()), float(pb.min()), float(pb.max())):
            return False
    return True


def _obb_hits_sphere(
    center: np.ndarray,
    axes: np.ndarray,
    half: np.ndarray,
    sphere_c: np.ndarray,
    sphere_r: float,
) -> bool:
    # Express sphere center in OBB local frame; clamp to box; compare.
    local = axes.T @ (np.asarray(sphere_c, dtype=float) - center)
    closest = np.clip(local, -half, half)
    return float(np.linalg.norm(local - closest)) < float(sphere_r)


def _obb_hits_obstacle(
    center: np.ndarray,
    axes: np.ndarray,
    half: np.ndarray,
    obs: Obstacle,
) -> bool:
    oc = np.asarray(obs.pose.xyz, dtype=float)
    if obs.type == "sphere":
        return _obb_hits_sphere(center, axes, half, oc, float(obs.radius or 0.05))
    if obs.type == "aabb":
        size = np.asarray(obs.size or [0.1, 0.1, 0.1], dtype=float)
        return _obb_hits_aabb(center, axes, half, oc, size)
    return _obb_hits_sphere(center, axes, half, oc, float(obs.radius or 0.05))


def validate_state_reason(
    robot: "RobotModel",
    scene: SceneState,
    q: np.ndarray,
    *,
    obstacles: Optional[list[Obstacle]] = None,
) -> str | None:
    """Return None if valid, else a short Chinese reason."""
    q = np.asarray(q, dtype=float).reshape(-1)
    if not robot.in_limits(q):
        return "关节超限位"

    obs_list = obstacles if obstacles is not None else [o for o in scene.obstacles if o.enabled]
    frames = robot.fk(q)
    r = float(getattr(robot, "link_radius_approx", 0.04))
    for i in range(1, len(frames)):
        p0 = frames[i - 1][:3, 3]
        p1 = frames[i][:3, 3]
        for obs in obs_list:
            if _capsule_hits_obstacle(p0, p1, r, obs):
                return f"与障碍「{obs.id}」碰撞"

    # Tool: prefer oriented box (tight), fallback to legacy spheres.
    tool_obb = None
    if hasattr(robot, "tool_obb"):
        tool_obb = robot.tool_obb(q)  # type: ignore[attr-defined]
    if tool_obb is not None:
        center, axes, half = tool_obb
        for obs in obs_list:
            if _obb_hits_obstacle(center, axes, half, obs):
                return f"工具与障碍「{obs.id}」碰撞"
    elif hasattr(robot, "tool_spheres"):
        for lc, lrad in robot.tool_spheres(q):  # type: ignore[attr-defined]
            for obs in obs_list:
                oc = np.asarray(obs.pose.xyz, dtype=float)
                if obs.type == "sphere":
                    if float(np.linalg.norm(lc - oc)) < (float(obs.radius or 0.05) + lrad):
                        return f"工具与障碍「{obs.id}」碰撞"
                elif obs.type == "aabb":
                    if _sphere_hits_aabb(lc, lrad, oc, np.asarray(obs.size or [0.1, 0.1, 0.1], float)):
                        return f"工具与障碍「{obs.id}」碰撞"
    return None


class CollisionChecker:
    def __init__(self, robot: "RobotModel", scene: SceneState) -> None:
        self.robot = robot
        self.scene = scene
        # Cache enabled obstacles — avoids repeated filtering in hot loops.
        self._enabled = [o for o in scene.obstacles if o.enabled]
        # Exact-key validity LRU (tobytes). Safe: only hits identical float bit patterns.
        self._valid_cache: dict[bytes, bool] = {}
        self._valid_cache_cap = 4096
        self._cache_hits = 0
        self._cache_miss = 0

    def is_state_valid(self, q: np.ndarray) -> bool:
        q_a = np.asarray(q, dtype=float).reshape(-1)
        key = q_a.tobytes()
        cached = self._valid_cache.get(key)
        if cached is not None:
            self._cache_hits += 1
            return cached
        self._cache_miss += 1
        ok = validate_state_reason(self.robot, self.scene, q_a, obstacles=self._enabled) is None
        if len(self._valid_cache) >= self._valid_cache_cap:
            # Drop an arbitrary old entry (FIFO-ish via iterator).
            self._valid_cache.pop(next(iter(self._valid_cache)))
        self._valid_cache[key] = ok
        return ok

    def invalid_reason(self, q: np.ndarray) -> str | None:
        return validate_state_reason(self.robot, self.scene, q, obstacles=self._enabled)

    def is_segment_valid(self, a: np.ndarray, b: np.ndarray, resolution: float) -> bool:
        a = np.asarray(a, dtype=float).reshape(-1)
        b = np.asarray(b, dtype=float).reshape(-1)
        dist = float(np.linalg.norm(b - a))
        if dist < 1e-12:
            return self.is_state_valid(a)
        step = max(float(resolution), 1e-6)
        n = max(1, int(np.ceil(dist / step)))
        # Same discrete samples as uniform 0..n, but midpoint-first order rejects earlier
        # without changing the checked set (full resolution preserved).
        if not self.is_state_valid(a) or not self.is_state_valid(b):
            return False
        if n <= 1:
            return True
        order: list[int] = []
        seen = {0, n}
        stack = [(0, n)]
        while stack:
            lo, hi = stack.pop()
            if hi - lo <= 1:
                continue
            mid = (lo + hi) // 2
            if mid not in seen:
                seen.add(mid)
                order.append(mid)
            stack.append((mid, hi))
            stack.append((lo, mid))
        for i in order:
            t = i / n
            q = (1.0 - t) * a + t * b
            if not self.is_state_valid(q):
                return False
        return True
