"""Process-pool multi-seed wall-clock experiment (Windows-spawn safe)."""
from __future__ import annotations

import concurrent.futures
import os
import time

import numpy as np

from arm_planner.paths import examples_dir
from arm_planner.planners.bi_rrt import BiRRTPlanner
from arm_planner.scene.collision import CollisionChecker
from arm_planner.service import PlanningService
from arm_planner.types import PlanParams


def worker(payload: tuple) -> tuple:
    seed, start, goal = payload
    svc = PlanningService()
    case = examples_dir() / "cs66"
    svc.load_examples_bundle(
        case / "robot_cs66.yaml", case / "scene_cs66.yaml", case / "plan_defaults.yaml"
    )
    robot = svc.robot
    assert robot is not None
    params = PlanParams(
        space="joint",
        seed=int(seed),
        max_iterations=4000,
        goal_tolerance=0.12,
        step_size=0.18,
        collision_resolution=0.08,
        timeout_s=45,
        algorithm="bi_rrt",
        extra={"goal_bias": 0.25},
    )
    ch = CollisionChecker(robot, svc.scene)
    t0 = time.perf_counter()
    result = BiRRTPlanner().plan(
        np.asarray(start, dtype=float),
        np.asarray(goal, dtype=float),
        robot,
        ch,
        params,
        cancel=lambda: False,
    )
    return seed, result.success, (time.perf_counter() - t0) * 1000.0, result.metrics.n_iterations


def main() -> None:
    svc = PlanningService()
    case = examples_dir() / "cs66"
    svc.load_examples_bundle(
        case / "robot_cs66.yaml", case / "scene_cs66.yaml", case / "plan_defaults.yaml"
    )
    robot = svc.robot
    assert robot is not None
    checker = CollisionChecker(robot, svc.scene)
    rng = np.random.default_rng(0)
    start = goal = None
    for _ in range(3000):
        a = rng.uniform(robot.q_min, robot.q_max)
        b = rng.uniform(robot.q_min, robot.q_max)
        if (
            checker.is_state_valid(a)
            and checker.is_state_valid(b)
            and not checker.is_segment_valid(a, b, 0.08)
        ):
            start, goal = a.copy(), b.copy()
            break
    assert start is not None and goal is not None
    seeds = (7, 11, 13, 17, 19)
    payloads = [(s, start.tolist(), goal.tolist()) for s in seeds]

    t0 = time.perf_counter()
    serial = [worker(p) for p in payloads]
    t_serial = (time.perf_counter() - t0) * 1000.0

    t0 = time.perf_counter()
    with concurrent.futures.ProcessPoolExecutor(max_workers=min(5, os.cpu_count() or 2)) as pool:
        parallel = list(pool.map(worker, payloads))
    t_parallel = (time.perf_counter() - t0) * 1000.0

    best_s = min((r for r in serial if r[1]), key=lambda x: x[2])
    best_p = min((r for r in parallel if r[1]), key=lambda x: x[2])
    print("serial_wall_all_ms", round(t_serial, 1), "best", best_s)
    print("parallel_wall_all_ms", round(t_parallel, 1), "best", best_p)
    print(
        f"EXP_RESULT label=E4_process_pool serial_ms={t_serial:.1f} "
        f"parallel_ms={t_parallel:.1f} speedup={t_serial / t_parallel:.2f}x"
    )


if __name__ == "__main__":
    main()
