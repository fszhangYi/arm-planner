from __future__ import annotations

import time
from typing import Callable

import numpy as np

from arm_planner.planners import common as C
from arm_planner.planners._result import make_result
from arm_planner.scene.collision import CollisionChecker
from arm_planner.types import PlanParams, PlanResult


class InformedRRTStarPlanner:
    name = "informed_rrt_star"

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
        goal_bias = float(params.extra.get("goal_bias", 0.05))
        rewire_r = float(params.extra.get("rewire_radius", params.step_size * 3))
        informed = bool(params.extra.get("informed_after_first_solution", True))

        if not checker.is_state_valid(start) or not checker.is_state_valid(goal):
            return make_result(
                algorithm=self.name, params=params, robot=robot, start=start, goal=goal,
                seed=seed, t0=t0, success=False, message="start/goal invalid",
                path=[], n_nodes=0, n_iterations=0,
            )

        nodes = [start.copy()]
        parents = [-1]
        costs = [0.0]
        best_goal_idx = -1
        best_cost = float("inf")
        c_min = float(np.linalg.norm(goal - start))
        iterations = 0

        def sample() -> np.ndarray:
            if best_goal_idx < 0 or not informed:
                return C.goal_sampled(goal, q_min, q_max, goal_bias, rng)
            # Ellipsoid-ish informed sampling in joint space (axis-aligned approx)
            c_best = best_cost
            if c_best < c_min + 1e-9:
                return goal.copy()
            center = 0.5 * (start + goal)
            radii = 0.5 * (c_best) * np.ones_like(start)
            radii = np.maximum(radii, 1e-3)
            x = center + rng.uniform(-1, 1, size=start.shape) * radii
            # keep samples closer to start-goal line by blending
            x = 0.5 * x + 0.5 * (start + rng.random() * (goal - start))
            return np.clip(x, q_min, q_max)

        for iterations in range(1, int(params.max_iterations) + 1):
            if cancel():
                break
            q_rand = sample()
            near_i = C.nearest(nodes, q_rand)
            q_new = np.clip(C.steer(nodes[near_i], q_rand, float(params.step_size)), q_min, q_max)
            if not C.segment_valid(checker, nodes[near_i], q_new, float(params.collision_resolution)):
                continue
            best_p = near_i
            best_c = costs[near_i] + float(np.linalg.norm(q_new - nodes[near_i]))
            for i, n in enumerate(nodes):
                if float(np.linalg.norm(n - q_new)) > rewire_r:
                    continue
                cand = costs[i] + float(np.linalg.norm(q_new - n))
                if cand < best_c and C.segment_valid(checker, n, q_new, float(params.collision_resolution)):
                    best_c = cand
                    best_p = i
            nodes.append(q_new)
            parents.append(best_p)
            costs.append(best_c)
            new_i = len(nodes) - 1
            for i, n in enumerate(nodes[:-1]):
                if float(np.linalg.norm(n - q_new)) > rewire_r:
                    continue
                cand = costs[new_i] + float(np.linalg.norm(n - q_new))
                if cand + 1e-12 < costs[i] and C.segment_valid(
                    checker, q_new, n, float(params.collision_resolution)
                ):
                    parents[i] = new_i
                    costs[i] = cand
            if C.within_goal(q_new, goal, float(params.goal_tolerance)):
                cost_g = best_c + float(np.linalg.norm(goal - q_new))
                if C.segment_valid(checker, q_new, goal, float(params.collision_resolution)) and cost_g < best_cost:
                    if best_goal_idx < 0 or best_goal_idx >= len(nodes) or not np.allclose(nodes[best_goal_idx], goal):
                        nodes.append(goal.copy())
                        parents.append(new_i)
                        costs.append(cost_g)
                        best_goal_idx = len(nodes) - 1
                    else:
                        parents[best_goal_idx] = new_i
                        costs[best_goal_idx] = cost_g
                    best_cost = cost_g

        success = best_goal_idx >= 0
        path = C.reconstruct_path(nodes, parents, best_goal_idx) if success else []
        return make_result(
            algorithm=self.name, params=params, robot=robot, start=start, goal=goal,
            seed=seed, t0=t0, success=success,
            message="ok" if success else ("cancelled" if cancel() else "goal not reached"),
            path=path, n_nodes=len(nodes), n_iterations=iterations,
            nodes=nodes, parents=parents,
        )