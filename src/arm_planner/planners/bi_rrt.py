from __future__ import annotations

import time
from typing import Callable, Optional

import numpy as np

from arm_planner.planners import common as C
from arm_planner.planners._result import make_result
from arm_planner.planners.nn_index import NearestIndex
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
        bias = float(params.extra.get("goal_bias", 0.25))
        step = float(params.step_size)
        reso = float(params.collision_resolution)
        dof = int(start.size)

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

        tree_a = NearestIndex(dof)
        tree_b = NearestIndex(dof)
        par_a = [-1]
        par_b = [-1]
        tree_a.add(start)
        tree_b.add(goal)

        success = False
        meet_a = meet_b = -1
        iterations = 0

        def extend(tree: NearestIndex, parents: list[int], target: np.ndarray) -> Optional[int]:
            near_i = tree.nearest(target)
            q_near = tree.get(near_i)
            q_new = np.clip(C.steer(q_near, target, step), q_min, q_max)
            if not C.segment_valid(checker, q_near, q_new, reso):
                return None
            idx = tree.add(q_new)
            parents.append(near_i)
            return idx

        def try_bridge(ia: int) -> bool:
            nonlocal meet_a, meet_b, success
            jb = extend(tree_b, par_b, tree_a.get(ia))
            if jb is not None and C.segment_valid(checker, tree_a.get(ia), tree_b.get(jb), reso):
                meet_a, meet_b = ia, jb
                success = True
                return True
            jb2 = tree_b.nearest(tree_a.get(ia))
            if C.segment_valid(checker, tree_a.get(ia), tree_b.get(jb2), reso):
                meet_a, meet_b = ia, jb2
                success = True
                return True
            return False

        timeout = float(params.timeout_s or 0)
        for iterations in range(1, int(params.max_iterations) + 1):
            if cancel():
                return make_result(
                    algorithm=self.name, params=params, robot=robot, start=start, goal=goal,
                    seed=seed, t0=t0, success=False, message="cancelled",
                    path=[], n_nodes=len(tree_a) + len(tree_b), n_iterations=iterations,
                )
            if timeout > 0 and (time.perf_counter() - t0) > timeout:
                break

            u = rng.random()
            if u < bias:
                tip = tree_a.get(len(tree_a) - 1)
                q_rand = tree_b.get(tree_b.nearest(tip)).copy()
            else:
                q_rand = C.goal_sampled(goal, q_min, q_max, bias=0.0, rng=rng, start=start)

            ia = extend(tree_a, par_a, q_rand)
            if ia is not None and try_bridge(ia):
                break

            tree_a, tree_b = tree_b, tree_a
            par_a, par_b = par_b, par_a
            if success:
                meet_a, meet_b = meet_b, meet_a
                break

        path: list[np.ndarray] = []
        if success:
            if float(np.linalg.norm(tree_a.get(0) - start)) < 1e-9:
                ta, pa, tb, pb = tree_a, par_a, tree_b, par_b
                ia, ib = meet_a, meet_b
            else:
                ta, pa, tb, pb = tree_b, par_b, tree_a, par_a
                ia, ib = meet_b, meet_a
            path_a = C.reconstruct_path(ta.as_list(), pa, ia)
            path_b = C.reconstruct_path(tb.as_list(), pb, ib)
            path_b.reverse()
            path = path_a + path_b[1:]

        return make_result(
            algorithm=self.name, params=params, robot=robot, start=start, goal=goal,
            seed=seed, t0=t0, success=success,
            message="ok" if success else "goal not reached",
            path=path, n_nodes=len(tree_a) + len(tree_b), n_iterations=iterations,
        )
