"""Smoke: R5 path geometry optimize on elite_ec616 examples (no HTTP)."""
from __future__ import annotations

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from arm_planner.service import PlanningService  # noqa: E402

# Teach-ish (zigzag unit) + R5 demo detour (table+pillar blocks direct segment).
TEACH_START = [
    3.11804816198,
    -2.044827751637,
    2.061949431599,
    -1.47262155637,
    1.569749129244,
    -0.047088983219,
]
TEACH_GOAL = [
    3.178000221786,
    -2.180509647687,
    1.852195762094,
    -1.517022732541,
    1.453126228625,
    -0.209177710852,
]
EC616_START = [2.28624, -2.12658, 1.66393, -1.65629, 1.30951, -0.11071]
EC616_GOAL = [4.06453, -1.68556, 1.8265, -1.86809, 1.15855, -0.00759]


def main() -> int:
    svc = PlanningService()
    ex = ROOT / "config" / "examples" / "ec616"
    svc.load_examples_bundle(
        ex / "robot_ec616.yaml",
        ex / "scene_ec616.yaml",
        ex / "plan_defaults.yaml",
        profile_id="elite_ec616",
    )
    # Smoke must use packaged demo scene, not a drifted user override.
    svc.reload_builtin_scene(persist=False)
    start, goal = list(EC616_START), list(EC616_GOAL)

    # Synthetic zigzag on teach ends (clear of pillar): unit-test geometry stages.
    from arm_planner.scene.collision import CollisionChecker
    from arm_planner.trajectory.path_geometry import (
        PathOptimizeConfig,
        corner_cost,
        optimize_path_geometry,
    )
    import numpy as np

    zig = [
        np.asarray(TEACH_START, dtype=float),
        np.asarray(TEACH_START, dtype=float)
        + np.array([0.05, -0.08, 0.06, 0.04, -0.03, 0.02]),
        np.asarray(TEACH_START, dtype=float)
        + np.array([-0.04, 0.07, -0.05, -0.03, 0.05, -0.02]),
        np.asarray(TEACH_GOAL, dtype=float)
        + np.array([0.03, -0.04, 0.04, 0.02, -0.02, 0.01]),
        np.asarray(TEACH_GOAL, dtype=float),
    ]
    checker = CollisionChecker(svc.robot, svc.scene)
    zig_ok = all(checker.is_state_valid(p) for p in zig)
    if zig_ok:
        opt, rep_z = optimize_path_geometry(
            checker,
            zig,
            0.08,
            PathOptimizeConfig(
                shortcut_rounds=80,
                smooth_passes=5,
                clearance_passes=2,
                seed=7,
            ),
        )
        print(
            "zigzag:",
            f"wp {rep_z.before_waypoints}→{rep_z.after_waypoints}",
            f"len {rep_z.before_length:.4f}→{rep_z.after_length:.4f}",
            f"corner {rep_z.before_corner:.3f}→{rep_z.after_corner:.3f}",
            "stages=",
            rep_z.stages,
            "ok=",
            rep_z.ok,
            "msg=",
            rep_z.message,
        )
        if rep_z.ok:
            assert rep_z.after_length <= rep_z.before_length + 1e-9
            assert corner_cost(opt) <= corner_cost(zig) + 1e-9
        else:
            print("zigzag optimize rejected (collision after stages) — continue demo plan")
    else:
        print("zigzag skipped (synthetic points collide)")

    r0 = svc.run_plan(
        start,
        goal,
        {
            "algorithm": "bi_rrt",
            "seed": 7,
            "max_iterations": 12000,
            "timeout_s": 60,
            "extra": {"path_optimize": False, "collision_replan_attempts": 6},
        },
    )
    print(
        "baseline success=",
        r0.success,
        "msg=",
        (r0.metrics.message if r0.metrics else ""),
    )
    if not r0.success:
        print("FAIL: plan without R5")
        return 1
    print(f"baseline wp={r0.metrics.n_waypoints} len={r0.metrics.path_length:.4f}")
    if r0.metrics.n_waypoints < 5:
        print("FAIL: demo scene should force a multi-waypoint detour when R5 off")
        return 6

    rep = svc.optimize_last_path(
        extra={
            "path_optimize": {
                "shortcut_rounds": 64,
                "smooth_passes": 4,
                "clearance_passes": 2,
            }
        },
        regenerate_trajectory=True,
    )
    summary = {k: rep[k] for k in rep if k not in ("path", "trajectory")}
    print("R5 report:", summary)
    if not rep.get("ok"):
        print("FAIL: optimize not ok")
        return 2
    if rep["after_length"] > rep["before_length"] * 1.05 + 1e-6:
        print("FAIL: length grew too much")
        return 3
    if rep["after_waypoints"] >= rep["before_waypoints"]:
        print("FAIL: expected waypoint reduction on demo detour")
        return 7

    r1 = svc.run_plan(
        start,
        goal,
        {
            "algorithm": "bi_rrt",
            "seed": 7,
            "max_iterations": 12000,
            "timeout_s": 60,
            "extra": {"path_optimize": True, "collision_replan_attempts": 6},
        },
    )
    print(
        "with-R5 success=",
        r1.success,
        "wp=",
        r1.metrics.n_waypoints,
        "len=",
        f"{r1.metrics.path_length:.4f}",
    )
    if not r1.success:
        return 4
    if not svc.last_path_optimize or not svc.last_path_optimize.get("ok"):
        print("FAIL: missing last_path_optimize")
        return 5
    print("OK R5 smoke")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
