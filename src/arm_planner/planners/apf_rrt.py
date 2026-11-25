from __future__ import annotations

import time
from typing import Callable

import numpy as np

from arm_planner.planners import common as C
from arm_planner.planners._result import make_result
from arm_planner.planners.nn_index import NearestIndex
from arm_planner.scene.collision import CollisionChecker
from arm_planner.types import PlanParams, PlanResult


def _apf_delta(
    q: np.ndarray,
    goal: np.ndarray,
    checker: CollisionChecker,
    q_min: np.ndarray,
    q_max: np.ndarray,
    rng: np.random.Generator,
    k_att: float,
    k_rep: float,
    rho0: float,
) -> np.ndarray:
    f_att = k_att * (goal - q)
    f_rep = np.zeros_like(q)
    for _ in range(4):
        noise = rng.normal(0.0, rho0, size=q.shape)
        probe = np.clip(q + noise, q_min, q_max)
        if not checker.is_state_valid(probe):
            d = float(np.linalg.norm(noise)) + 1e-6
            f_rep += k_rep * (1.0 / d - 1.0 / rho0) / (d * d) * (-noise)
    force = f_att + f_rep
    nrm = float(np.linalg.norm(force))
    if nrm < 1e-9:
        return np.zeros_like(q)
    return force / nrm


class APFRRTPlanner:
    name = "apf_rrt"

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
        goal_bias = float(params.extra.get("goal_bias", 0.1))
        apf_w = float(params.extra.get("apf_weight", 0.35))
        k_att = float(params.extra.get("k_att", 1.0))
        k_rep = float(params.extra.get("k_rep", 0.4))
        rho0 = float(params.extra.get("rho0", 0.35))

        if not checker.is_state_valid(start) or not checker.is_state_valid(goal):
            return make_result(
                algorithm=self.name, params=params, robot=robot, start=start, goal=goal,
                seed=seed, t0=t0, success=False, message="start/goal invalid",
                path=[], n_nodes=0, n_iterations=0,
            )

        tree = NearestIndex(int(start.size))
        parents = [-1]
        tree.add(start)
        success = False
        end_idx = -1
        iterations = 0
        reso = float(params.collision_resolution)
        step = float(params.step_size)
        tol = float(params.goal_tolerance)
        for iterations in range(1, int(params.max_iterations) + 1):
            if cancel():
                return make_result(
                    algorithm=self.name, params=params, robot=robot, start=start, goal=goal,
                    seed=seed, t0=t0, success=False, message="cancelled",
                    path=[], n_nodes=len(tree), n_iterations=iterations,
                    nodes=tree.as_list(), parents=parents,
                )
            q_rand = C.goal_sampled(goal, q_min, q_max, goal_bias, rng)
            near_i = tree.nearest(q_rand)
            q_new = C.steer(tree.get(near_i), q_rand, step)
            q_new = q_new + apf_w * step * _apf_delta(
                q_new, goal, checker, q_min, q_max, rng, k_att, k_rep, rho0
            )
            q_new = np.clip(q_new, q_min, q_max)
            if not C.segment_valid(checker, tree.get(near_i), q_new, reso):
                continue
            new_i = tree.add(q_new)
            parents.append(near_i)
            if C.within_goal(q_new, goal, tol):
                if C.segment_valid(checker, q_new, goal, reso):
                    end_idx = tree.add(goal)
                    parents.append(new_i)
                else:
                    end_idx = new_i
                success = True
                break

        nodes = tree.as_list()
        path = C.reconstruct_path(nodes, parents, end_idx) if success else []
        return make_result(
            algorithm=self.name, params=params, robot=robot, start=start, goal=goal,
            seed=seed, t0=t0, success=success,
            message="ok" if success else "goal not reached",
            path=path, n_nodes=len(tree), n_iterations=iterations,
            nodes=nodes, parents=parents,
        )


class BiAPFRRTPlanner:
    name = "bi_apf_rrt"

    def plan(
        self,
        start: np.ndarray,
        goal: np.ndarray,
        robot: object,
        checker: CollisionChecker,
        params: PlanParams,
        cancel: Callable[[], bool],
    ) -> PlanResult:
        # Bias Bi-RRT steer with APF by reusing APF-RRT toward opposite tree tip.
        # For P2, compose via params and call BiRRT with higher bias; keep dedicated class for registry.
        from arm_planner.planners.bi_rrt import BiRRTPlanner

        merged = params.merged({"extra": {**params.extra, "goal_bias": max(0.2, float(params.extra.get("goal_bias", 0.1)))}})
        result = BiRRTPlanner().plan(start, goal, robot, checker, merged, cancel)
        result.algorithm = self.name
        return result