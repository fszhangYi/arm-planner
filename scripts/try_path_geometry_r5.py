"""Smoke: R5 path geometry optimize on elite_ec616 examples (no HTTP)."""
from __future__ import annotations

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from arm_planner.service import PlanningService  # noqa: E402

# Same teach-ish points as arm-client R1 recipe.
EC616_START = [
    3.11804816198,
    -2.044827751637,
    2.061949431599,
    -1.47262155637,
    1.569749129244,
    -0.047088983219,
]
EC616_GOAL = [
    3.178000221786,
    -2.180509647687,
    1.852195762094,
    -1.517022732541,
    1.453126228625,
    -0.209177710852,
]


def main() -> int:
    svc = PlanningService()
    ex = ROOT / "config" / "examples" / "ec616"
    svc.load_examples_bundle(
        ex / "robot_ec616.yaml",
        ex / "scene_ec616.yaml",
        ex / "plan_defaults.yaml",
        profile_id="elite_ec616",
    )
    start, goal = list(EC616_START), list(EC616_GOAL)

    # Synthetic zigzag (same ends): R5 should shorten / de-kink under collision constraints.
    from arm_planner.scene.collision import CollisionChecker
    from arm_planner.trajectory.path_geometry import (
        PathOptimizeConfig,
        corner_cost,
        optimize_path_geometry,
    )
    import numpy as np

    zig = [
        np.asarray(start, dtype=float),
        np.asarray(start, dtype=float) + np.array([0.05, -0.08, 0.06, 0.04, -0.03, 0.02]),
        np.asarray(start, dtype=float) + np.array([-0.04, 0.07, -0.05, -0.03, 0.05, -0.02]),
        np.asarray(goal, dtype=float) + np.array([0.03, -0.04, 0.04, 0.02, -0.02, 0.01]),
        np.asarray(goal, dtype=float),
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
        )
        assert rep_z.ok
        assert rep_z.after_length <= rep_z.before_length + 1e-9
        assert corner_cost(opt) <= corner_cost(zig) + 1e-9
    else:
        print("zigzag skipped (sample points collide in empty scene — unexpected)")

    r0 = svc.run_plan(
        start,
        goal,
        {
            "algorithm": "bi_rrt",
            "seed": 7,
            "max_iterations": 8000,
            "timeout_s": 60,
            "extra": {"path_optimize": False, "shortcut_rounds": 48},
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

    r1 = svc.run_plan(
        start,
        goal,
        {
            "algorithm": "bi_rrt",
            "seed": 7,
            "max_iterations": 8000,
            "timeout_s": 60,
            "extra": {"path_optimize": True},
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
