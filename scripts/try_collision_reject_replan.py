"""Smoke: colliding timed traj must not be published; replan or fail cleanly."""
from __future__ import annotations

import sys
from pathlib import Path
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from arm_planner.service import PlanningService  # noqa: E402


def main() -> int:
    svc = PlanningService()
    ex = ROOT / "config" / "examples"
    svc.load_examples_bundle(
        ex / "robot_dh_6r.yaml",
        ex / "scene_table.yaml",
        ex / "plan_defaults.yaml",
    )
    start = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
    goal = [-0.6, 0.3, 0.2, -0.2, 0.4, 0.1]

    # 1) Normal plan still works.
    ok = svc.run_plan(
        start,
        goal,
        {"algorithm": "bi_rrt", "seed": 42, "extra": {"path_optimize": False}},
    )
    assert ok.success and ok.path, "expected normal success"
    assert svc.last_trajectory is not None
    print("normal ok wp=", ok.metrics.n_waypoints)

    # 2) Force every timed verify to fail → must end success=false, empty path, no traj.
    fake = {
        "ok": False,
        "collision_count": 3,
        "points_checked": 10,
        "segments_checked": 9,
        "collisions": [{"index": 1, "reason": "forced"}],
        "source": "timed",
    }
    with patch.object(PlanningService, "verify_trajectory_collision", return_value=fake):
        bad = svc.run_plan(
            start,
            goal,
            {
                "algorithm": "bi_rrt",
                "seed": 42,
                "extra": {
                    "path_optimize": False,
                    "collision_replan_attempts": 3,
                    "collision_replan_seed_stride": 1,
                },
            },
        )
    print("forced-collision success=", bad.success, "path_len=", len(bad.path or []))
    print("warnings=", bad.warnings)
    assert bad.success is False
    assert not bad.path
    assert svc.last_trajectory is None
    assert "碰撞" in (bad.metrics.message or "") or any(
        "碰撞" in str(w) for w in (bad.warnings or [])
    )
    print("OK collision reject + replan exhaust")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
