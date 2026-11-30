"""Smoke: R9 CHOMP-lite on elite_ec616 R5 demo scene (no HTTP)."""
from __future__ import annotations

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from arm_planner.service import PlanningService  # noqa: E402

EC616_START = [3.40229, -2.02772, 2.4, -1.28138, 1.74618, 0.13735]
EC616_GOAL = [2.46256, -2.11891, 1.94526, -1.37923, 0.95834, 0.68826]


def main() -> int:
    svc = PlanningService()
    ex = ROOT / "config" / "examples" / "ec616"
    svc.load_examples_bundle(
        ex / "robot_ec616.yaml",
        ex / "scene_ec616.yaml",
        ex / "plan_defaults.yaml",
        profile_id="elite_ec616",
    )
    svc.reload_builtin_scene(persist=False)

    base = {
        "algorithm": "bi_rrt",
        "seed": 3,
        "max_iterations": 12000,
        "timeout_s": 60,
        "extra": {
            "path_optimize": True,
            "traj_optimize": False,
            "collision_replan_attempts": 6,
        },
    }
    off = svc.run_plan(EC616_START, EC616_GOAL, base)
    print(
        "OFF:",
        "ok=",
        off.success,
        "wp=",
        off.metrics.n_waypoints if off.metrics else None,
        "msg=",
        off.metrics.message if off.metrics else "",
    )
    r9off = svc.get_last_traj_optimize()
    print("  traj_optimize report:", r9off.get("message"))

    on_params = dict(base)
    on_params["extra"] = {
        "path_optimize": True,
        "traj_optimize": {
            "enabled": True,
            "n_points": 40,
            "max_iters": 30,
            "w_obstacle": 8.0,
            "obstacle_epsilon_m": 0.06,
        },
        "collision_replan_attempts": 6,
    }
    on = svc.run_plan(EC616_START, EC616_GOAL, on_params)
    print(
        "ON:",
        "ok=",
        on.success,
        "wp=",
        on.metrics.n_waypoints if on.metrics else None,
        "msg=",
        on.metrics.message if on.metrics else "",
    )
    rep = svc.get_last_traj_optimize()
    print(
        "  R9:",
        rep.get("message"),
        "| smooth",
        round(float(rep.get("before_smooth_cost") or 0), 4),
        "→",
        round(float(rep.get("after_smooth_cost") or 0), 4),
        "| obs",
        round(float(rep.get("before_obs_cost") or 0), 4),
        "→",
        round(float(rep.get("after_obs_cost") or 0), 4),
        "| ok=",
        rep.get("ok"),
    )

    # Raw RRT (R5 off) should show clear smooth/obs drop under CHOMP.
    raw = svc.run_plan(
        EC616_START,
        EC616_GOAL,
        {
            "algorithm": "bi_rrt",
            "seed": 3,
            "max_iterations": 12000,
            "timeout_s": 60,
            "extra": {
                "path_optimize": False,
                "traj_optimize": False,
                "collision_replan_attempts": 6,
            },
        },
    )
    if not raw.success:
        print("FAIL: raw RRT for CHOMP input")
        return 3
    wb = svc.optimize_last_traj(
        extra={
            "traj_optimize": {
                "n_points": 48,
                "max_iters": 50,
                "w_obstacle": 12.0,
                "obstacle_epsilon_m": 0.08,
            }
        },
        regenerate_trajectory=False,
    )
    print(
        "raw→CHOMP:",
        wb.get("message"),
        "smooth",
        round(float(wb.get("before_smooth_cost") or 0), 4),
        "→",
        round(float(wb.get("after_smooth_cost") or 0), 4),
        "obs",
        round(float(wb.get("before_obs_cost") or 0), 4),
        "→",
        round(float(wb.get("after_obs_cost") or 0), 4),
    )
    if not wb.get("ok"):
        print("FAIL: CHOMP on raw path rejected")
        return 4
    if float(wb.get("after_smooth_cost") or 0) > float(wb.get("before_smooth_cost") or 0) + 1e-6:
        print("FAIL: smooth cost increased")
        return 5
    if float(wb.get("after_obs_cost") or 0) > float(wb.get("before_obs_cost") or 0) + 1e-6:
        print("FAIL: obs cost increased")
        return 6

    if not on.success and not off.success:
        print("FAIL: neither OFF nor ON planned")
        return 1
    if on.success and not rep.get("enabled"):
        print("FAIL: ON run but R9 report disabled")
        return 1
    if on.success and rep.get("ok") is False:
        print("FAIL: R9 rejected path")
        return 2
    print("R9 smoke OK")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
