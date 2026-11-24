from __future__ import annotations

from typing import Callable, Protocol

import numpy as np

from arm_planner.scene.collision import CollisionChecker
from arm_planner.types import PlanParams, PlanResult


class Planner(Protocol):
    name: str

    def plan(
        self,
        start: np.ndarray,
        goal: np.ndarray,
        robot: object,
        checker: CollisionChecker,
        params: PlanParams,
        cancel: Callable[[], bool],
    ) -> PlanResult: ...