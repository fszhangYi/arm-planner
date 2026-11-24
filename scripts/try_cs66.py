"""Smoke-test arm-planner with sensors-arm Elite CS66 MDH."""

from __future__ import annotations

import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

import numpy as np

from arm_planner.paths import examples_dir
from arm_planner.service import PlanningService


def deg_list(vals: list[float]) -> list[float]:
    return [math.radians(v) for v in vals]


def main() -> int:
    case = examples_dir() / "cs66"
    svc = PlanningService()
    info = svc.load_examples_bundle(
        case / "robot_cs66.yaml",
        case / "scene_cs66.yaml",
        case / "plan_defaults.yaml",
    )
    robot = svc.robot
    assert robot is not None
    print("loaded", info["robot"]["name"], "convention=", robot.convention)

    # FK check vs teach pose1 flange position (mm→m in yaml)
    import yaml

    meta = yaml.safe_load((case / "robot_cs66.yaml").read_text(encoding="utf-8"))
    q1 = np.asarray(deg_list(meta["teach_pose1_joint_deg"]), dtype=float)
    ee = robot.endeffector(q1)[:3, 3]
    target = np.asarray(meta["teach_pose1_xyz_m"], dtype=float)
    err_mm = float(np.linalg.norm(ee - target) * 1000.0)
    print(f"FK teach pose1 |xyz err| = {err_mm:.4f} mm  ee={ee}")
    if err_mm > 5.0:
        print("WARN: FK residual larger than 5 mm — check MDH import")

    start = deg_list(meta["teach_pose1_joint_deg"])
    goal = deg_list(meta["teach_pose8_joint_deg"])
    print("planning teach1 -> teach8 with rrt / bi_rrt / apf_rrt …")
    cmp = svc.run_compare(
        ["rrt", "bi_rrt", "apf_rrt"],
        start,
        goal,
        {"seed": 7, "max_iterations": 8000, "goal_tolerance": 0.15},
    )
    for row in cmp.ranking:
        print(
            f"  {row['algorithm']}: success={row['success']} "
            f"length={row['path_length']:.3f} time_ms={row['time_ms']:.1f}"
        )
    best = next((r for r in cmp.runs if r.success), None)
    if best is None:
        print("FAIL: no algorithm found a path")
        return 1
    traj = svc.trajectory_fk(best)
    print(
        f"OK trajectory frames={len(traj['frames'])} "
        f"obstacles={len(traj['obstacles'])} algo={best.algorithm}"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
