from __future__ import annotations

import heapq
import time
from typing import Callable

import numpy as np

from arm_planner.planners import common as C
from arm_planner.planners._result import make_result
from arm_planner.scene.collision import CollisionChecker
from arm_planner.types import PlanParams, PlanResult


class AStarPlanner:
    name = "astar"

    def plan(
        self,
        start: np.ndarray,
        goal: np.ndarray,
        robot: object,
        checker: CollisionChecker,
        params: PlanParams,
        cancel: Callable[[], bool],
    ) -> PlanResult:
        t0 = time.perf_counter()
        seed = int(params.seed if params.seed is not None else 0)
        start = np.asarray(start, dtype=float).reshape(-1)
        goal = np.asarray(goal, dtype=float).reshape(-1)
        res = float(params.extra.get("grid_resolution", params.step_size))
        q_min = np.asarray(robot.q_min, dtype=float)  # type: ignore[attr-defined]
        q_max = np.asarray(robot.q_max, dtype=float)  # type: ignore[attr-defined]

        def key(q: np.ndarray) -> tuple:
            return tuple(np.round((q - q_min) / res).astype(int).tolist())

        if not checker.is_state_valid(start):
            return make_result(
                algorithm=self.name, params=params, robot=robot, start=start, goal=goal,
                seed=seed, t0=t0, success=False, message="start state invalid",
                path=[], n_nodes=0, n_iterations=0,
            )

        start_k = key(start)
        goal_k = key(goal)
        open_heap: list[tuple[float, int, tuple]] = []
        counter = 0
        heapq.heappush(open_heap, (0.0, counter, start_k))
        came: dict[tuple, tuple | None] = {start_k: None}
        gscore = {start_k: 0.0}
        q_of = {start_k: start.copy()}
        expansions = 0
        offsets = []
        # 6-connected in joint space (too many DOF for full 3^n)
        for i in range(start.size):
            for s in (-1, 1):
                off = np.zeros(start.size)
                off[i] = s
                offsets.append(off)

        success = False
        end_k = None
        while open_heap and expansions < int(params.max_iterations):
            if cancel():
                return make_result(
                    algorithm=self.name, params=params, robot=robot, start=start, goal=goal,
                    seed=seed, t0=t0, success=False, message="cancelled",
                    path=[], n_nodes=len(q_of), n_iterations=expansions,
                )
            _, _, current = heapq.heappop(open_heap)
            expansions += 1
            cq = q_of[current]
            if C.within_goal(cq, goal, float(params.goal_tolerance)):
                success = True
                end_k = current
                break
            for off in offsets:
                nq = np.clip(cq + off * res, q_min, q_max)
                if not C.segment_valid(checker, cq, nq, float(params.collision_resolution)):
                    continue
                nk = key(nq)
                tentative = gscore[current] + float(np.linalg.norm(nq - cq))
                if tentative + 1e-12 < gscore.get(nk, float("inf")):
                    came[nk] = current
                    gscore[nk] = tentative
                    q_of[nk] = nq
                    h = float(np.linalg.norm(nq - goal))
                    counter += 1
                    heapq.heappush(open_heap, (tentative + h, counter, nk))

        path: list[np.ndarray] = []
        message = "goal not reached"
        if success and end_k is not None:
            cur: tuple | None = end_k
            while cur is not None:
                path.append(q_of[cur])
                cur = came[cur]
            path.reverse()
            if not C.within_goal(path[-1], goal, float(params.goal_tolerance)):
                if C.segment_valid(checker, path[-1], goal, float(params.collision_resolution)):
                    path.append(goal.copy())
            message = "ok"
        return make_result(
            algorithm=self.name, params=params, robot=robot, start=start, goal=goal,
            seed=seed, t0=t0, success=success, message=message,
            path=path, n_nodes=len(q_of), n_iterations=expansions,
        )