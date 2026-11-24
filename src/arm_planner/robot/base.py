from __future__ import annotations

from typing import Protocol

import numpy as np

from arm_planner.types import RobotSummary


class RobotModel(Protocol):
    name: str
    dof: int
    joint_names: list[str]
    q_min: np.ndarray
    q_max: np.ndarray
    link_radius_approx: float
    warnings: list[str]

    def summary(self) -> RobotSummary: ...

    def in_limits(self, q: np.ndarray) -> bool: ...

    def clamp(self, q: np.ndarray) -> np.ndarray: ...

    def fk(self, q: np.ndarray) -> list[np.ndarray]: ...

    def endeffector(self, q: np.ndarray) -> np.ndarray: ...

    def approx_link_spheres(self, q: np.ndarray) -> list[tuple[np.ndarray, float]]: ...