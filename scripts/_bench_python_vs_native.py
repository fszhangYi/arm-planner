"""Compare python vs native (C++) backends on CS66 L0 collision + Bi-RRT."""
from __future__ import annotations

import copy
import time

import numpy as np

from arm_planner.native_bridge import NativePlannerSession, native_available
from arm_planner.paths import examples_dir
from arm_planner.planners.bi_rrt import BiRRTPlanner
from arm_planner.scene.collision import CollisionChecker
from arm_planner.service import PlanningService
from arm_planner.types import PlanParams, SceneState


def main() -> None:
    print("native_available", native_available())
    assert native_available(), "build native first: scripts/build_native.ps1"

    s = PlanningService()
    c = examples_dir() / "cs66"
    s.load_examples_bundle(c / "robot_cs66.yaml", c / "scene_cs66.yaml", c / "plan_defaults.yaml")
    robot = s.robot
    assert robot is not None
    # Fair compare: L0 capsules (native scope)
    scene = SceneState(
        frame=s.scene.frame,
        obstacles=list(s.scene.obstacles),
        collision_mode="sphere_approx",
        check_self_collision=False,
    )
    with s._lock:
        s.scene = scene

    py_ch = CollisionChecker(robot, scene)
    nat = NativePlannerSession(robot, scene)

    # --- Phase A: state agreement ---
    rng = np.random.default_rng(0)
    mismatch = 0
    n = 400
    t_py = t_na = 0.0
    for _ in range(n):
        q = rng.uniform(robot.q_min, robot.q_max)
        t0 = time.perf_counter()
        a = py_ch.is_state_valid(q)
        t_py += time.perf_counter() - t0
        t0 = time.perf_counter()
        b = nat.is_state_valid(q)
        t_na += time.perf_counter() - t0
        if bool(a) != bool(b):
            mismatch += 1
    print(
        f"state_agree mismatches={mismatch}/{n}  "
        f"python_ms={t_py*1000:.1f} native_ms={t_na*1000:.1f}  "
        f"speedup_x={(t_py/t_na) if t_na>0 else float('inf'):.2f}"
    )

    # hard pair under L0
    start = goal = None
    for _ in range(5000):
        a = rng.uniform(robot.q_min, robot.q_max)
        b = rng.uniform(robot.q_min, robot.q_max)
        if py_ch.is_state_valid(a) and py_ch.is_state_valid(b) and not py_ch.is_segment_valid(a, b, 0.08):
            start, goal = a, b
            break
    assert start is not None
    print("hard_pair_dist", round(float(np.linalg.norm(goal - start)), 3))

    params = PlanParams(
        space="joint",
        seed=7,
        max_iterations=6000,
        goal_tolerance=0.12,
        step_size=0.18,
        collision_resolution=0.08,
        timeout_s=90,
        algorithm="bi_rrt",
        extra={"goal_bias": 0.25},
    )
    seeds = (7, 11, 13)

    def run_python(seeds_):
        pl = BiRRTPlanner()
        times, iters, oks = [], [], 0
        for seed in seeds_:
            p = copy.deepcopy(params)
            p.seed = seed
            ch = CollisionChecker(robot, scene)
            t0 = time.perf_counter()
            r = pl.plan(start, goal, robot, ch, p, cancel=lambda: False)
            times.append((time.perf_counter() - t0) * 1000)
            iters.append(r.metrics.n_iterations)
            oks += int(r.success)
        return sum(times) / len(times), sum(iters) / len(iters), oks, len(seeds_)

    def run_native(seeds_):
        times, iters, oks = [], [], 0
        for seed in seeds_:
            p = {
                "seed": seed,
                "max_iterations": params.max_iterations,
                "goal_tolerance": params.goal_tolerance,
                "step_size": params.step_size,
                "collision_resolution": params.collision_resolution,
                "timeout_s": params.timeout_s,
                "goal_bias": 0.25,
            }
            t0 = time.perf_counter()
            r = nat.plan_bi_rrt(start, goal, p)
            times.append((time.perf_counter() - t0) * 1000)
            iters.append(int(r.get("n_iterations") or 0))
            oks += int(bool(r.get("success")))
        return sum(times) / len(times), sum(iters) / len(iters), oks, len(seeds_)

    py_ms, py_it, py_ok, py_n = run_python(seeds)
    na_ms, na_it, na_ok, na_n = run_native(seeds)
    print(
        f"BiRRT python  mean_ms={py_ms:.1f} ok={py_ok}/{py_n} mean_iters={py_it:.1f}"
    )
    print(
        f"BiRRT native  mean_ms={na_ms:.1f} ok={na_ok}/{na_n} mean_iters={na_it:.1f}"
    )
    if na_ms > 0:
        print(f"BiRRT speedup_x={py_ms/na_ms:.2f}  (python/native)")

    # service route switch smoke
    s.set_planner_backend("python")
    with s._lock:
        s.scene = scene
    r1 = s.run_plan(start.tolist(), goal.tolist(), {**params.to_dict(), "seed": 7, "extra": {"goal_bias": 0.25, "backend": "python"}})
    s.set_planner_backend("native")
    r2 = s.run_plan(start.tolist(), goal.tolist(), {**params.to_dict(), "seed": 7, "extra": {"goal_bias": 0.25, "backend": "native"}})
    print(
        "service python",
        r1.success,
        round(r1.metrics.time_ms, 1),
        [w for w in (r1.warnings or []) if "backend" in w],
    )
    print(
        "service native",
        r2.success,
        round(r2.metrics.time_ms, 1),
        [w for w in (r2.warnings or []) if "backend" in w or "native" in w],
    )


if __name__ == "__main__":
    main()
