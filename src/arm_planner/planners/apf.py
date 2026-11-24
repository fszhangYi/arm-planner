from __future__ import annotations

import time
from typing import Callable

import numpy as np

from arm_planner.planners import common as C
from arm_planner.planners._result import make_result
from arm_planner.scene.collision import CollisionChecker
from arm_planner.types import PlanParams, PlanResult


class APFPlanner:
    name = "apf"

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
        rng = np.random.default_rng(seed)
        start = np.asarray(start, dtype=float).reshape(-1)
        goal = np.asarray(goal, dtype=float).reshape(-1)
        q_min = np.asarray(robot.q_min, dtype=float)  # type: ignore[attr-defined]
        q_max = np.asarray(robot.q_max, dtype=float)  # type: ignore[attr-defined]
        k_att = float(params.extra.get("k_att", 1.0))
        k_rep = float(params.extra.get("k_rep", 0.4))
        rho0 = float(params.extra.get("rho0", 0.35))
        step = float(params.extra.get("step", params.step_size))
        max_steps = int(params.extra.get("max_steps", params.max_iterations))

        if not checker.is_state_valid(start):
            return make_result(
                algorithm=self.name, params=params, robot=robot, start=start, goal=goal,
                seed=seed, t0=t0, success=False, message="start state invalid",
                path=[], n_nodes=0, n_iterations=0,
            )

        q = start.copy()
        path = [q.copy()]
        success = False
        message = "local minimum or timeout"
        for it in range(1, max_steps + 1):
            if cancel():
                return make_result(
                    algorithm=self.name, params=params, robot=robot, start=start, goal=goal,
                    seed=seed, t0=t0, success=False, message="cancelled",
                    path=path, n_nodes=len(path), n_iterations=it,
                )
            if C.within_goal(q, goal, float(params.goal_tolerance)):
                success = True
                message = "ok"
                break
            f_att = k_att * (goal - q)
            f_rep = np.zeros_like(q)
            # Joint-space proxy repulsion from invalid nearby samples
            for _ in range(6):
                noise = rng.normal(0.0, rho0, size=q.shape)
                probe = np.clip(q + noise, q_min, q_max)
                if not checker.is_state_valid(probe):
                    d = float(np.linalg.norm(noise)) + 1e-6
                    f_rep += k_rep * (1.0 / d - 1.0 / rho0) / (d * d) * (-noise)
            force = f_att + f_rep
            nrm = float(np.linalg.norm(force))
            if nrm < 1e-9:
                force = rng.normal(0.0, 1.0, size=q.shape)
                nrm = float(np.linalg.norm(force))
            q_new = np.clip(q + step * force / nrm, q_min, q_max)
            if not C.segment_valid(checker, q, q_new, float(params.collision_resolution)):
                # random escape
                q_new = C.sample_uniform(q_min, q_max, rng)
                if not C.segment_valid(checker, q, q_new, float(params.collision_resolution)):
                    continue
            q = q_new
            path.append(q.copy())

        if success and not np.allclose(path[-1], goal):
            if C.segment_valid(checker, path[-1], goal, float(params.collision_resolution)):
                path.append(goal.copy())
        return make_result(
            algorithm=self.name, params=params, robot=robot, start=start, goal=goal,
            seed=seed, t0=t0, success=success, message=message,
            path=path if success else path, n_nodes=len(path), n_iterations=len(path),
        )