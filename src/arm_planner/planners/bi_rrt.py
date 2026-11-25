from __future__ import annotations

import time
from typing import Callable

import numpy as np

from arm_planner.planners import common as C
from arm_planner.planners._result import make_result
from arm_planner.scene.collision import CollisionChecker
from arm_planner.types import PlanParams, PlanResult


class BiRRTPlanner:
    name = "bi_rrt"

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
        bias = float(params.extra.get("goal_bias", 0.1))

        start_bad = checker.invalid_reason(start) if hasattr(checker, "invalid_reason") else (
            None if checker.is_state_valid(start) else "limits/collision"
        )
        goal_bad = checker.invalid_reason(goal) if hasattr(checker, "invalid_reason") else (
            None if checker.is_state_valid(goal) else "limits/collision"
        )
        if start_bad or goal_bad:
            parts = []
            if start_bad:
                parts.append(f"起点无效（{start_bad}）")
            if goal_bad:
                parts.append(f"终点无效（{goal_bad}）")
            return make_result(
                algorithm=self.name, params=params, robot=robot, start=start, goal=goal,
                seed=seed, t0=t0, success=False, message="；".join(parts),
                path=[], n_nodes=0, n_iterations=0,
            )

        a_nodes = [start.copy()]
        a_par = [-1]
        b_nodes = [goal.copy()]
        b_par = [-1]
        success = False
        meet_a = meet_b = -1
        iterations = 0

        def extend(nodes, parents, target):
            near_i = C.nearest(nodes, target)
            q_new = np.clip(C.steer(nodes[near_i], target, float(params.step_size)), q_min, q_max)
            if not C.segment_valid(checker, nodes[near_i], q_new, float(params.collision_resolution)):
                return None
            nodes.append(q_new)
            parents.append(near_i)
            return len(nodes) - 1

        for iterations in range(1, int(params.max_iterations) + 1):
            if cancel():
                return make_result(
                    algorithm=self.name, params=params, robot=robot, start=start, goal=goal,
                    seed=seed, t0=t0, success=False, message="cancelled",
                    path=[], n_nodes=len(a_nodes) + len(b_nodes), n_iterations=iterations,
                )
            if rng.random() < bias:
                q_rand = b_nodes[C.nearest(b_nodes, a_nodes[-1])].copy()
            else:
                q_rand = C.goal_sampled(
                    goal, q_min, q_max, bias=0.0, rng=rng, start=start
                )
            ia = extend(a_nodes, a_par, q_rand)
            if ia is None:
                a_nodes, b_nodes = b_nodes, a_nodes
                a_par, b_par = b_par, a_par
                continue
            jb = extend(b_nodes, b_par, a_nodes[ia])
            if jb is not None and C.segment_valid(
                checker, a_nodes[ia], b_nodes[jb], float(params.collision_resolution)
            ):
                success = True
                meet_a, meet_b = ia, jb
                break
            # swap trees each iteration for balance
            a_nodes, b_nodes = b_nodes, a_nodes
            a_par, b_par = b_par, a_par
            if success:
                meet_a, meet_b = meet_b, meet_a
                break

        path: list[np.ndarray] = []
        if success:
            # after possible swaps, identify which tree holds start
            if float(np.linalg.norm(a_nodes[0] - start)) < 1e-9:
                ta, pa, tb, pb = a_nodes, a_par, b_nodes, b_par
                ia, ib = meet_a, meet_b
            else:
                ta, pa, tb, pb = b_nodes, b_par, a_nodes, a_par
                ia, ib = meet_b, meet_a
            path_a = C.reconstruct_path(ta, pa, ia)
            path_b = C.reconstruct_path(tb, pb, ib)
            path_b.reverse()
            path = path_a + path_b[1:]

        return make_result(
            algorithm=self.name, params=params, robot=robot, start=start, goal=goal,
            seed=seed, t0=t0, success=success,
            message="ok" if success else "goal not reached",
            path=path, n_nodes=len(a_nodes) + len(b_nodes), n_iterations=iterations,
        )