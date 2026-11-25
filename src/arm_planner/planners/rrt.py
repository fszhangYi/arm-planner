from __future__ import annotations

import time
import uuid
from typing import Callable

import numpy as np

from arm_planner.planners import common as C
from arm_planner.scene.collision import CollisionChecker
from arm_planner.types import JointState, PathMetrics, PlanParams, PlanResult, TreeNode, TreeSummary


class RRTPlanner:
    name = "rrt"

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
        goal_bias = float(params.extra.get("goal_bias", 0.1))

        start = np.asarray(start, dtype=float).reshape(-1)
        goal = np.asarray(goal, dtype=float).reshape(-1)
        q_min = np.asarray(robot.q_min, dtype=float)  # type: ignore[attr-defined]
        q_max = np.asarray(robot.q_max, dtype=float)  # type: ignore[attr-defined]

        warnings: list[str] = []
        start_bad = checker.invalid_reason(start) if hasattr(checker, "invalid_reason") else (
            None if checker.is_state_valid(start) else "limits/collision"
        )
        goal_bad = checker.invalid_reason(goal) if hasattr(checker, "invalid_reason") else (
            None if checker.is_state_valid(goal) else "limits/collision"
        )
        if start_bad:
            return self._fail(
                start, goal, seed, robot, params, t0, 0, 1, f"起点无效（{start_bad}）", warnings
            )
        if goal_bad:
            return self._fail(
                start, goal, seed, robot, params, t0, 0, 1, f"终点无效（{goal_bad}）", warnings
            )

        nodes = [start.copy()]
        parents = [-1]
        success = False
        end_idx = -1
        iterations = 0

        for iterations in range(1, int(params.max_iterations) + 1):
            if cancel():
                return self._fail(
                    start, goal, seed, robot, params, t0, iterations, len(nodes), "cancelled", warnings
                )
            q_rand = C.goal_sampled(goal, q_min, q_max, goal_bias, rng, start=start)
            near_i = C.nearest(nodes, q_rand)
            q_new = C.steer(nodes[near_i], q_rand, float(params.step_size))
            q_new = np.clip(q_new, q_min, q_max)
            if not C.segment_valid(checker, nodes[near_i], q_new, float(params.collision_resolution)):
                continue
            nodes.append(q_new)
            parents.append(near_i)
            # Only succeed when the true goal can be connected (no fake success).
            if C.within_goal(q_new, goal, float(params.goal_tolerance)):
                if C.segment_valid(checker, q_new, goal, float(params.collision_resolution)):
                    nodes.append(goal.copy())
                    parents.append(len(nodes) - 2)
                    end_idx = len(nodes) - 1
                    success = True
                    break

        path_np: list[np.ndarray] = []
        message = "goal not reached"
        if success and end_idx >= 0:
            path_np = C.reconstruct_path(nodes, parents, end_idx)
            message = "ok"
        elapsed_ms = (time.perf_counter() - t0) * 1000.0
        tree = None
        if params.return_tree:
            tree = self._tree_summary(nodes, parents, int(params.tree_max_nodes))

        return PlanResult(
            job_id=str(uuid.uuid4()),
            algorithm=self.name,
            success=success,
            space=params.space,
            seed_used=seed,
            start=JointState(start.tolist()),
            goal=JointState(goal.tolist()),
            path=[JointState(p.tolist()) for p in path_np],
            metrics=PathMetrics(
                path_length=C.path_length(path_np),
                n_waypoints=len(path_np),
                n_nodes=len(nodes),
                n_iterations=iterations,
                time_ms=elapsed_ms,
                success=success,
                message=message,
            ),
            tree=tree,
            robot_name=getattr(robot, "name", ""),
            warnings=warnings,
        )

    def _fail(
        self,
        start: np.ndarray,
        goal: np.ndarray,
        seed: int,
        robot: object,
        params: PlanParams,
        t0: float,
        iterations: int,
        n_nodes: int,
        message: str,
        warnings: list[str],
    ) -> PlanResult:
        return PlanResult(
            job_id=str(uuid.uuid4()),
            algorithm=self.name,
            success=False,
            space=params.space,
            seed_used=seed,
            start=JointState(start.tolist()),
            goal=JointState(goal.tolist()),
            path=[],
            metrics=PathMetrics(
                path_length=0.0,
                n_waypoints=0,
                n_nodes=n_nodes,
                n_iterations=iterations,
                time_ms=(time.perf_counter() - t0) * 1000.0,
                success=False,
                message=message,
            ),
            robot_name=getattr(robot, "name", ""),
            warnings=warnings,
        )

    @staticmethod
    def _tree_summary(nodes: list[np.ndarray], parents: list[int], max_nodes: int) -> TreeSummary:
        total = len(nodes)
        truncated = total > max_nodes
        take = min(total, max_nodes)
        out = [
            TreeNode(id=i, q=nodes[i].tolist(), parent=parents[i] if parents[i] >= 0 else None)
            for i in range(take)
        ]
        return TreeSummary(nodes=out, truncated=truncated, total_nodes=total)