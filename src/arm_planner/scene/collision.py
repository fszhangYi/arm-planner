from __future__ import annotations

from typing import TYPE_CHECKING

import numpy as np

from arm_planner.types import Obstacle, SceneState

if TYPE_CHECKING:
    from arm_planner.robot.base import RobotModel


def _obstacle_spheres(obs: Obstacle) -> list[tuple[np.ndarray, float]]:
    center = np.asarray(obs.pose.xyz, dtype=float)
    if obs.type == "sphere":
        r = float(obs.radius or 0.05)
        return [(center, r)]
    if obs.type == "aabb":
        size = np.asarray(obs.size or [0.1, 0.1, 0.1], dtype=float)
        # Circumscribed sphere for fast approx.
        r = 0.5 * float(np.linalg.norm(size))
        return [(center, r)]
    # mesh: treat as small sphere at pose until mesh mode is enabled
    return [(center, float(obs.radius or 0.05))]


class CollisionChecker:
    def __init__(self, robot: "RobotModel", scene: SceneState) -> None:
        self.robot = robot
        self.scene = scene

    def is_state_valid(self, q: np.ndarray) -> bool:
        q = np.asarray(q, dtype=float).reshape(-1)
        if not self.robot.in_limits(q):
            return False
        link_spheres = self.robot.approx_link_spheres(q)
        for obs in self.scene.obstacles:
            if not obs.enabled:
                continue
            for oc, orad in _obstacle_spheres(obs):
                for lc, lrad in link_spheres:
                    if float(np.linalg.norm(lc - oc)) < (orad + lrad):
                        return False
        return True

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