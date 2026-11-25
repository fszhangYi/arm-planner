from __future__ import annotations

from typing import TYPE_CHECKING, Any, Optional

import numpy as np

from arm_planner.types import Obstacle, SceneState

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


def _segment_aabb_dist2(
    p0: np.ndarray,
    p1: np.ndarray,
    box_center: np.ndarray,
    box_size: np.ndarray,
) -> float:
    """Squared distance between a segment and an AABB (world-aligned)."""
    # Sample along segment with adaptive count; exact capsule-AABB is heavier.
    half = 0.5 * np.asarray(box_size, dtype=float)
    d = p1 - p0
    length = float(np.linalg.norm(d))
    n = max(2, int(np.ceil(length / max(0.5 * float(np.min(half)), 0.02))))
    n = min(n, 24)
    best = float("inf")
    for i in range(n + 1):
        t = i / n
        p = p0 + d * t
        delta = p - box_center
        closest = np.clip(delta, -half, half)
        best = min(best, float(np.sum((delta - closest) ** 2)))
    return best


def _capsule_hits_obstacle(p0: np.ndarray, p1: np.ndarray, radius: float, obs: Obstacle) -> bool:
    oc = np.asarray(obs.pose.xyz, dtype=float)
    if obs.type == "sphere":
        orad = float(obs.radius or 0.05)
        # Distance from point to segment.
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


def _obb_hits_aabb(
    center: np.ndarray,
    axes: np.ndarray,
    half: np.ndarray,
    box_center: np.ndarray,
    box_size: np.ndarray,
) -> bool:
    """SAT between oriented box and world AABB."""
    box_half = 0.5 * np.asarray(box_size, dtype=float)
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


def validate_state_reason(robot: "RobotModel", scene: SceneState, q: np.ndarray) -> str | None:
    """Return None if valid, else a short Chinese reason."""
    q = np.asarray(q, dtype=float).reshape(-1)
    if not robot.in_limits(q):
        return "关节超限位"

    frames = robot.fk(q)
    r = float(getattr(robot, "link_radius_approx", 0.04))
    for i in range(1, len(frames)):
        p0 = frames[i - 1][:3, 3]
        p1 = frames[i][:3, 3]
        for obs in scene.obstacles:
            if not obs.enabled:
                continue
            if _capsule_hits_obstacle(p0, p1, r, obs):
                return f"与障碍「{obs.id}」碰撞"

    # Tool: prefer oriented box (tight), fallback to legacy spheres.
    tool_obb = None
    if hasattr(robot, "tool_obb"):
        tool_obb = robot.tool_obb(q)  # type: ignore[attr-defined]
    if tool_obb is not None:
        center, axes, half = tool_obb
        for obs in scene.obstacles:
            if not obs.enabled:
                continue
            if _obb_hits_obstacle(center, axes, half, obs):
                return f"工具与障碍「{obs.id}」碰撞"
    elif hasattr(robot, "tool_spheres"):
        for lc, lrad in robot.tool_spheres(q):  # type: ignore[attr-defined]
            for obs in scene.obstacles:
                if not obs.enabled:
                    continue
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

    def is_state_valid(self, q: np.ndarray) -> bool:
        return validate_state_reason(self.robot, self.scene, q) is None

    def invalid_reason(self, q: np.ndarray) -> str | None:
        return validate_state_reason(self.robot, self.scene, q)

    def is_segment_valid(self, a: np.ndarray, b: np.ndarray, resolution: float) -> bool:
        a = np.asarray(a, dtype=float).reshape(-1)
        b = np.asarray(b, dtype=float).reshape(-1)
        dist = float(np.linalg.norm(b - a))
        if dist < 1e-12:
            return self.is_state_valid(a)
        n = max(1, int(np.ceil(dist / max(resolution, 1e-6))))
        for i in range(n + 1):
            t = i / n
            q = (1.0 - t) * a + t * b
            if not self.is_state_valid(q):
                return False
        return True
