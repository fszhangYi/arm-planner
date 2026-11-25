"""Compare quality-preserving compute speedups vs pre-opt baseline (same resolution)."""
from __future__ import annotations

import time

import numpy as np

from arm_planner.paths import examples_dir
from arm_planner.planners import common as C
from arm_planner.planners.bi_rrt import BiRRTPlanner
from arm_planner.planners.nn_index import NearestIndex
from arm_planner.scene import collision as col
from arm_planner.scene.collision import CollisionChecker
from arm_planner.service import PlanningService
from arm_planner.types import PlanParams

SEEDS = (7, 11, 13)


def segment_sequential(self, a, b, resolution):  # noqa: ANN001
    a = np.asarray(a, dtype=float).reshape(-1)
    b = np.asarray(b, dtype=float).reshape(-1)
    dist = float(np.linalg.norm(b - a))
    if dist < 1e-12:
        return self.is_state_valid(a)
    step = max(float(resolution), 1e-6)
    n = max(1, int(np.ceil(dist / step)))
    if not self.is_state_valid(a) or not self.is_state_valid(b):
        return False
    if n <= 1:
        return True
    for i in range(1, n):
        t = i / n
        q = (1.0 - t) * a + t * b
        if not self.is_state_valid(q):
            return False
    return True


_ORIG_OBB = col._obb_hits_aabb
_ORIG_SEG = CollisionChecker.is_segment_valid
_ORIG_NN = NearestIndex.nearest


def obb_no_broadphase(center, axes, half, box_center, box_size):  # noqa: ANN001
    box_half = 0.5 * np.asarray(box_size, dtype=float)
    a_axes = axes
    b_axes = np.eye(3)
    test_axes = [a_axes[:, i] for i in range(3)] + [b_axes[:, i] for i in range(3)]
    for i in range(3):
        for j in range(3):
            cross = np.cross(a_axes[:, i], b_axes[:, j])
            n = float(np.linalg.norm(cross))
            if n > 1e-9:
                test_axes.append(cross / n)
    a_corners = col._obb_corners(center, axes, half)
    b_min = box_center - box_half
    b_max = box_center + box_half
    b_corners = np.array(
        [
            [b_min[0], b_min[1], b_min[2]],
            [b_min[0], b_min[1], b_max[2]],
            [b_min[0], b_max[1], b_min[2]],
            [b_min[0], b_max[1], b_max[2]],
            [b_max[0], b_min[1], b_min[2]],
            [b_max[0], b_min[1], b_max[2]],
            [b_max[0], b_max[1], b_min[2]],
            [b_max[0], b_max[1], b_max[2]],
        ],
        dtype=float,
    )
    for axis in test_axes:
        pa = a_corners @ axis
        pb = b_corners @ axis
        if not col._intervals_overlap(float(pa.min()), float(pa.max()), float(pb.min()), float(pb.max())):
            return False
    return True


def list_nearest(self, q):  # noqa: ANN001
    """Pre-opt path: python list + C.nearest (rebuilds matrix each query). Exact L2."""
    if self._n <= 0:
        raise RuntimeError("empty")
    nodes = [self._data[i] for i in range(self._n)]
    return C.nearest(nodes, q)


def apply_mode(*, use_nn: bool, mid_first: bool, obb_bp: bool) -> None:
    CollisionChecker.is_segment_valid = _ORIG_SEG if mid_first else segment_sequential
    col._obb_hits_aabb = _ORIG_OBB if obb_bp else obb_no_broadphase
    NearestIndex.nearest = _ORIG_NN if use_nn else list_nearest


def restore() -> None:
    CollisionChecker.is_segment_valid = _ORIG_SEG
    col._obb_hits_aabb = _ORIG_OBB
    NearestIndex.nearest = _ORIG_NN


def main() -> None:
    svc = PlanningService()
    case = examples_dir() / "cs66"
    svc.load_examples_bundle(case / "robot_cs66.yaml", case / "scene_cs66.yaml", case / "plan_defaults.yaml")
    robot = svc.robot
    assert robot is not None
    checker = CollisionChecker(robot, svc.scene)

    rng = np.random.default_rng(0)
    start = goal = None
    for _ in range(3000):
        a = rng.uniform(robot.q_min, robot.q_max)
        b = rng.uniform(robot.q_min, robot.q_max)
        if checker.is_state_valid(a) and checker.is_state_valid(b) and not checker.is_segment_valid(a, b, 0.08):
            start, goal = a.copy(), b.copy()
            break
    if start is None or goal is None:
        raise SystemExit("no colliding pair")
    print(f"pair_dist={float(np.linalg.norm(goal - start)):.3f}")

    base_params = PlanParams(
        space="joint",
        seed=7,
        max_iterations=4000,
        goal_tolerance=0.12,
        step_size=0.18,
        collision_resolution=0.08,
        timeout_s=45,
        algorithm="bi_rrt",
        extra={"goal_bias": 0.25},
    )

    modes = [
        ("BASE", False, False, False),
        ("OPT", True, True, True),
    ]
    means: dict[str, float] = {}
    for label, use_nn, mid_first, obb_bp in modes:
        times: list[float] = []
        oks = 0
        apply_mode(use_nn=use_nn, mid_first=mid_first, obb_bp=obb_bp)
        for seed in SEEDS:
            p = PlanParams(
                space=base_params.space,
                seed=seed,
                max_iterations=base_params.max_iterations,
                goal_tolerance=base_params.goal_tolerance,
                step_size=base_params.step_size,
                collision_resolution=base_params.collision_resolution,
                timeout_s=base_params.timeout_s,
                algorithm=base_params.algorithm,
                extra=dict(base_params.extra),
            )
            ch = CollisionChecker(robot, svc.scene)
            pl = BiRRTPlanner()
            t0 = time.perf_counter()
            r = pl.plan(start, goal, robot, ch, p, cancel=lambda: False)
            dt = (time.perf_counter() - t0) * 1000.0
            times.append(dt)
            oks += int(r.success)
            print(
                f"  {label} seed={seed}: {dt:.0f}ms success={r.success} "
                f"iters={r.metrics.n_iterations} nodes={r.metrics.n_nodes}"
            )
        restore()
        mean = sum(times) / len(times)
        means[label] = mean
        print(f"{label}: mean_ms={mean:.1f} ok={oks}/{len(SEEDS)}")

    # Hot-path microbench: state validity / OBB / nearest
    qs = [rng.uniform(robot.q_min, robot.q_max) for _ in range(200)]
    apply_mode(use_nn=False, mid_first=False, obb_bp=False)
    ch0 = CollisionChecker(robot, svc.scene)
    t0 = time.perf_counter()
    for q in qs:
        ch0.is_state_valid(q)
    t_state_base = (time.perf_counter() - t0) * 1000
    restore()
    apply_mode(use_nn=True, mid_first=True, obb_bp=True)
    ch1 = CollisionChecker(robot, svc.scene)
    t0 = time.perf_counter()
    for q in qs:
        ch1.is_state_valid(q)
    t_state_opt = (time.perf_counter() - t0) * 1000
    restore()

    idx = NearestIndex(int(robot.dof), capacity=2048)
    for q in qs:
        idx.add(q)
    q_query = qs[0]
    t0 = time.perf_counter()
    for _ in range(500):
        list_nearest(idx, q_query)
    t_nn_base = (time.perf_counter() - t0) * 1000
    t0 = time.perf_counter()
    for _ in range(500):
        _ORIG_NN(idx, q_query)
    t_nn_opt = (time.perf_counter() - t0) * 1000

    base = means["BASE"]
    opt = means["OPT"]
    pct = (base - opt) / base * 100.0 if base > 0 else 0.0
    print("---")
    print(f"state_valid 200x: base={t_state_base:.1f}ms opt={t_state_opt:.1f}ms "
          f"improve={(t_state_base-t_state_opt)/t_state_base*100:.1f}%")
    print(f"nearest 500x@200: base={t_nn_base:.1f}ms opt={t_nn_opt:.1f}ms "
          f"improve={(t_nn_base-t_nn_opt)/t_nn_base*100:.1f}%")
    print(f"E2E_BI_RRT: base_mean_ms={base:.1f} opt_mean_ms={opt:.1f}")
    print(f"IMPROVE_PCT={pct:.1f}")
    print(f"SPEEDUP_X={base/opt:.2f}" if opt > 0 else "SPEEDUP_X=inf")


if __name__ == "__main__":
    main()
