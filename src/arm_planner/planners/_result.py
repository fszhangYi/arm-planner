from __future__ import annotations

import time
import uuid
from typing import Optional, Sequence

import numpy as np

from arm_planner.planners import common as C
from arm_planner.types import JointState, PathMetrics, PlanParams, PlanResult, TreeNode, TreeSummary


def make_result(
    *,
    algorithm: str,
    params: PlanParams,
    robot: object,
    start: np.ndarray,
    goal: np.ndarray,
    seed: int,
    t0: float,
    success: bool,
    message: str,
    path: Sequence[np.ndarray],
    n_nodes: int,
    n_iterations: int,
    nodes: Optional[list[np.ndarray]] = None,
    parents: Optional[list[int]] = None,
    warnings: Optional[list[str]] = None,
) -> PlanResult:
    path_list = [np.asarray(p, dtype=float).reshape(-1) for p in path]
    tree = None
    if params.return_tree and nodes is not None and parents is not None:
        total = len(nodes)
        take = min(total, int(params.tree_max_nodes))
        tree = TreeSummary(
            nodes=[
                TreeNode(id=i, q=nodes[i].tolist(), parent=parents[i] if parents[i] >= 0 else None)
                for i in range(take)
            ],
            truncated=total > take,
            total_nodes=total,
        )
    return PlanResult(
        job_id=str(uuid.uuid4()),
        algorithm=algorithm,
        success=success,
        space=params.space,
        seed_used=seed,
        start=JointState(start.tolist()),
        goal=JointState(goal.tolist()),
        path=[JointState(p.tolist()) for p in path_list],
        metrics=PathMetrics(
            path_length=C.path_length(path_list),
            n_waypoints=len(path_list),
            n_nodes=n_nodes,
            n_iterations=n_iterations,
            time_ms=(time.perf_counter() - t0) * 1000.0,
            success=success,
            message=message,
        ),
        tree=tree,
        robot_name=getattr(robot, "name", ""),
        warnings=list(warnings or []),
    )