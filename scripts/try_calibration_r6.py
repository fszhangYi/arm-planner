"""Smoke: R6 calibration APIs on elite_ec616 (no HTTP)."""
from __future__ import annotations

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from arm_planner.service import PlanningService  # noqa: E402


def main() -> int:
    svc = PlanningService()
    ex = ROOT / "config" / "examples" / "ec616"
    svc.load_examples_bundle(
        ex / "robot_ec616.yaml",
        ex / "scene_ec616.yaml",
        ex / "plan_defaults.yaml",
        profile_id="elite_ec616",
    )
    cal = svc.get_calibration()
    print("inertia:", cal["inertia"]["message"], "usable=", cal["inertia"]["usable"])
    assert cal["inertia"]["ok"]
    assert cal["viz"]["joint_offset_rad"]

    q = [
        3.11804816198,
        -2.044827751637,
        2.061949431599,
        -1.47262155637,
        1.569749129244,
        -0.047088983219,
    ]
    fk = svc.fk_pose(q)
    # Self-check: model vs itself must pass
    rep = svc.calibrate_fk_check(q, measured_xyz=fk["pose"]["xyz"], measured_rpy=fk["pose"]["rpy"])
    print("fk-check self:", rep["message"], "ok=", rep["ok"])
    assert rep["ok"]
    assert rep["pos_err_m"] < 1e-9

    # IK seed keep: zero pose must not replace seed when failed
    bad = svc.ik_pose([0.0, 0.0, 0.0], [0.0, 0.0, 0.0], q)
    print(
        "ik keep_seed:",
        bad["ok"],
        "kept=",
        bad.get("kept_seed"),
        "residual=",
        round(bad["residual"], 4),
    )
    assert not bad["ok"]
    assert bad.get("kept_seed") is True
    assert all(abs(a - b) < 1e-12 for a, b in zip(bad["q"], q))

    path = svc.persist_calibration()
    print("persisted:", path)
    assert path and Path(path).exists()

    print("OK R6 smoke")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
