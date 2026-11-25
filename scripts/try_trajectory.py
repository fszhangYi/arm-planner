"""Smoke: plan → timed trapezoidal trajectory."""
from __future__ import annotations

import sys
from pathlib import Path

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
    result = svc.run_plan(start, goal, {"algorithm": "bi_rrt", "seed": 42})
    print(
        f"plan success={result.success} waypoints={result.metrics.n_waypoints} "
        f"msg={result.metrics.message}"
    )
    if not result.success:
        return 3
    traj = svc.get_last_trajectory(include_samples=True)
    print(
        f"traj duration={traj['duration']:.4f}s samples={traj['n_samples']} "
        f"densified={traj['densified_waypoints']} dt={traj['dt']}"
    )
    s0, s1 = traj["samples"][0], traj["samples"][-1]
    print(f"t0={s0['t']:.3f} q0={['%.3f' % v for v in s0['q']]}")
    print(f"tT={s1['t']:.3f} qT={['%.3f' % v for v in s1['q']]}")
    # Endpoint should match path ends; velocities near zero.
    assert abs(s0["t"]) < 1e-9
    assert abs(s1["t"] - traj["duration"]) < 1e-6
    assert max(abs(v) for v in s0["qd"]) < 1e-6
    assert max(abs(v) for v in s1["qd"]) < 1e-6
    print("OK")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
