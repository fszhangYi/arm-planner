"""A/B bench for collision/planner experiments. Prints EXP_RESULT lines for the log."""
from __future__ import annotations

import argparse
import time

import numpy as np

from arm_planner.paths import examples_dir
from arm_planner.planners.bi_rrt import BiRRTPlanner
from arm_planner.scene.collision import CollisionChecker
from arm_planner.service import PlanningService
from arm_planner.types import PlanParams

SEEDS = (7, 11, 13)


def load():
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
    if start is None or goal is None:
        raise SystemExit("no pair")
    return svc, robot, start, goal, rng


def bench_e2e(robot, scene, start, goal, label: str) -> dict:
    times = []
    oks = 0
    iters = []
    nodes = []
    for seed in SEEDS:
        p = PlanParams(
            space="joint",
            seed=seed,
            max_iterations=4000,
            goal_tolerance=0.12,
            step_size=0.18,
            collision_resolution=0.08,
            timeout_s=45,
            algorithm="bi_rrt",
            extra={"goal_bias": 0.25},
        )
        ch = CollisionChecker(robot, scene)
        pl = BiRRTPlanner()
        t0 = time.perf_counter()
        r = pl.plan(start, goal, robot, ch, p, cancel=lambda: False)
        dt = (time.perf_counter() - t0) * 1000.0
        times.append(dt)
        oks += int(r.success)
        iters.append(r.metrics.n_iterations)
        nodes.append(r.metrics.n_nodes)
        print(f"  {label} seed={seed}: {dt:.0f}ms ok={r.success} iters={r.metrics.n_iterations}")
    mean = sum(times) / len(times)
    print(f"EXP_RESULT label={label} mean_ms={mean:.1f} ok={oks}/{len(SEEDS)} "
          f"mean_iters={sum(iters)/len(iters):.1f} mean_nodes={sum(nodes)/len(nodes):.1f}")
    return {"label": label, "mean_ms": mean, "oks": oks, "times": times}


def bench_state(robot, scene, rng, label: str, n: int = 400) -> float:
    ch = CollisionChecker(robot, scene)
    qs = [rng.uniform(robot.q_min, robot.q_max) for _ in range(n)]
    # warmup
    for q in qs[:20]:
        ch.is_state_valid(q)
    t0 = time.perf_counter()
    hits = 0
    for q in qs:
        hits += int(ch.is_state_valid(q))
    ms = (time.perf_counter() - t0) * 1000.0
    print(f"EXP_RESULT label={label}_state n={n} ms={ms:.1f} free={hits}")
    return ms


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--label", default="CURRENT")
    ap.add_argument("--state-only", action="store_true")
    args = ap.parse_args()
    svc, robot, start, goal, rng = load()
    print(f"pair_dist={float(np.linalg.norm(goal - start)):.3f} label={args.label}")
    if args.state_only:
        bench_state(robot, svc.scene, rng, args.label)
    else:
        bench_state(robot, svc.scene, rng, args.label)
        bench_e2e(robot, svc.scene, start, goal, args.label)


if __name__ == "__main__":
    main()
