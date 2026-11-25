"""Bench L0 / aabb / mesh(FCL) ± self-collision + trajectory verify (CS66)."""
from __future__ import annotations

import copy
import time

import numpy as np

from arm_planner.paths import examples_dir
from arm_planner.planners.bi_rrt import BiRRTPlanner
from arm_planner.scene.collision import CollisionChecker
from arm_planner.scene.fcl_backend import fcl_available
from arm_planner.service import PlanningService
from arm_planner.types import PlanParams, SceneState


def _mean(xs: list[float]) -> float:
    return sum(xs) / len(xs) if xs else 0.0


def find_hard_pair(robot, scene: SceneState, seed: int = 0):
    """Find free endpoints whose segment collides (search under given scene)."""
    ch = CollisionChecker(robot, scene)
    rng = np.random.default_rng(seed)
    qmin, qmax = robot.q_min, robot.q_max
    for _ in range(5000):
        a = rng.uniform(qmin, qmax)
        b = rng.uniform(qmin, qmax)
        if ch.is_state_valid(a) and ch.is_state_valid(b) and not ch.is_segment_valid(a, b, 0.08):
            return a.copy(), b.copy()
    raise RuntimeError("no hard pair found")


def run_plans(robot, scene: SceneState, start, goal, seeds, params: PlanParams):
    pl = BiRRTPlanner()
    times: list[float] = []
    iters: list[int] = []
    oks = 0
    for seed in seeds:
        p = copy.deepcopy(params)
        p.seed = seed
        ch = CollisionChecker(robot, scene)
        t0 = time.perf_counter()
        r = pl.plan(start, goal, robot, ch, p, cancel=lambda: False)
        times.append((time.perf_counter() - t0) * 1000)
        iters.append(int(r.metrics.n_iterations))
        oks += int(r.success)
    return _mean(times), _mean([float(x) for x in iters]), oks, len(seeds), min(times), max(times)


def main() -> None:
    print("fcl_available", fcl_available())
    s = PlanningService()
    c = examples_dir() / "cs66"
    s.load_examples_bundle(c / "robot_cs66.yaml", c / "scene_cs66.yaml", c / "plan_defaults.yaml")
    robot = s.robot
    assert robot is not None
    base = s.scene
    print(
        "pack",
        robot.has_collision_geometry,
        "fcl",
        bool(robot.collision_pack and robot.collision_pack.fcl_models),
        "n_meshes",
        getattr(robot.collision_pack, "n_meshes", 0),
    )

    # Find hard pair under L0 (fast); reuse across modes
    scene_l0 = SceneState(
        frame=base.frame,
        obstacles=list(base.obstacles),
        collision_mode="sphere_approx",
        check_self_collision=False,
    )
    t_find = time.perf_counter()
    start, goal = find_hard_pair(robot, scene_l0, seed=0)
    print(
        "hard_pair_dist",
        round(float(np.linalg.norm(goal - start)), 3),
        "find_ms",
        round((time.perf_counter() - t_find) * 1000, 1),
    )

    modes = [
        ("sphere_approx", False, (7, 11, 13), 60.0),
        ("aabb", False, (7, 11, 13), 90.0),
        ("aabb", True, (7, 11, 13), 90.0),
        ("mesh", False, (7, 11, 13), 120.0),
        ("mesh", True, (7, 11), 120.0),  # fewer seeds — FCL+self heavier
    ]

    print("\n=== state validity (50 pairs home+start) ===")
    q0 = np.zeros(6)
    for mode, self_c, _, _ in modes:
        sc = SceneState(
            frame=base.frame,
            obstacles=list(base.obstacles),
            collision_mode=mode,
            check_self_collision=self_c,
        )
        ch = CollisionChecker(robot, sc)
        t0 = time.perf_counter()
        for _ in range(50):
            ch.is_state_valid(q0)
            ch.is_state_valid(start)
        dt = (time.perf_counter() - t0) * 1000 / 50
        print(
            f"  {mode:14s} self={int(self_c)}  home={ch.is_state_valid(q0)}  "
            f"start={ch.is_state_valid(start)}  avg_pair_ms={dt:.2f}"
        )

    print("\n=== Bi-RRT hard pair ===")
    rows = []
    for mode, self_c, seeds, timeout in modes:
        sc = SceneState(
            frame=base.frame,
            obstacles=list(base.obstacles),
            collision_mode=mode,
            check_self_collision=self_c,
        )
        params = PlanParams(
            space="joint",
            seed=7,
            max_iterations=6000,
            goal_tolerance=0.12,
            step_size=0.18,
            collision_resolution=0.08,
            timeout_s=timeout,
            algorithm="bi_rrt",
            extra={"goal_bias": 0.25},
        )
        mean_ms, mean_it, oks, n, tmin, tmax = run_plans(robot, sc, start, goal, seeds, params)
        print(
            f"  {mode:14s} self={int(self_c)}  mean_ms={mean_ms:.1f}  "
            f"ok={oks}/{n}  mean_iters={mean_it:.1f}  min={tmin:.0f} max={tmax:.0f}"
        )
        rows.append((mode, self_c, mean_ms, mean_it, oks, n))

    print("\n=== trajectory verify (mesh+self) ===")
    sc = SceneState(
        frame=base.frame,
        obstacles=list(base.obstacles),
        collision_mode="mesh",
        check_self_collision=True,
    )
    with s._lock:
        s.scene = sc
    params = PlanParams(
        space="joint",
        seed=7,
        max_iterations=6000,
        goal_tolerance=0.12,
        step_size=0.18,
        collision_resolution=0.08,
        timeout_s=120,
        algorithm="bi_rrt",
        extra={"goal_bias": 0.25},
    )
    r = s.run_plan(start.tolist(), goal.tolist(), params.to_dict())
    print("plan", r.success, "wps", r.metrics.n_waypoints, "ms", round(r.metrics.time_ms, 1))
    if r.success:
        v = s.verify_trajectory_collision(stride=2)
        print(
            "verify ok=",
            v["ok"],
            "checked=",
            v["checked"],
            "collisions=",
            len(v["collisions"]),
            "mode=",
            v["collision_mode"],
            "self=",
            v["check_self_collision"],
        )

    print("\n=== SUMMARY_ROWS ===")
    for mode, self_c, mean_ms, mean_it, oks, n in rows:
        print(f"{mode}\tself={self_c}\tmean_ms={mean_ms:.1f}\tok={oks}/{n}\titers={mean_it:.1f}")


if __name__ == "__main__":
    main()
