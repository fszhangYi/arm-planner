from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

from arm_planner.paths import examples_dir
from arm_planner.service import PlanningService, ServiceError


def _build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(prog="arm_planner", description="Arm path planner CLI")
    sub = p.add_subparsers(dest="cmd", required=True)

    plan = sub.add_parser("plan", help="Run a joint-space plan (P0)")
    plan.add_argument("--robot", type=Path, default=None, help="robot yaml")
    plan.add_argument("--scene", type=Path, default=None, help="scene yaml")
    plan.add_argument("--defaults", type=Path, default=None, help="plan_defaults yaml")
    plan.add_argument("--case", type=Path, default=None, help="case dir with robot/scene/plan yaml")
    plan.add_argument("--start", type=str, required=True, help="comma-separated joint start")
    plan.add_argument("--goal", type=str, required=True, help="comma-separated joint goal")
    plan.add_argument("--algorithm", type=str, default=None)
    plan.add_argument("--seed", type=int, default=None)
    plan.add_argument("--json", action="store_true", help="print full JSON result")

    web = sub.add_parser("web", help="Start FastAPI web UI (P1)")
    web.add_argument("--host", default="127.0.0.1")
    web.add_argument("--port", type=int, default=7050)
    web.add_argument("--no-examples", action="store_true")

    sub.add_parser("algorithms", help="List registered algorithms")
    return p


def _parse_vec(text: str) -> list[float]:
    return [float(x.strip()) for x in text.split(",") if x.strip()]


def main(argv: list[str] | None = None) -> int:
    args = _build_parser().parse_args(argv)
    svc = PlanningService()

    if args.cmd == "algorithms":
        print("\n".join(svc.algorithms()))
        return 0

    if args.cmd == "web":
        from arm_planner.web.server import run_uvicorn

        print(f"[arm-planner] web http://{args.host}:{args.port}/")
        run_uvicorn(host=args.host, port=args.port, load_examples=not args.no_examples)
        return 0

    if args.cmd == "plan":
        ex = examples_dir()
        try:
            if args.case:
                svc.load_case_dir(args.case)
            else:
                robot = args.robot or (ex / "robot_dh_6r.yaml")
                scene = args.scene or (ex / "scene_table.yaml")
                defaults = args.defaults or (ex / "plan_defaults.yaml")
                svc.load_examples_bundle(robot, scene, defaults)
            override = {}
            if args.algorithm:
                override["algorithm"] = args.algorithm
            if args.seed is not None:
                override["seed"] = args.seed
            result = svc.run_plan(_parse_vec(args.start), _parse_vec(args.goal), override or None)
        except ServiceError as e:
            print(f"ERROR [{e.code}] {e.message}", file=sys.stderr)
            return 2
        except Exception as e:
            print(f"ERROR {e}", file=sys.stderr)
            return 1

        if args.json:
            print(json.dumps(result.to_dict(), ensure_ascii=False, indent=2))
        else:
            m = result.metrics
            print(f"success={result.success} algo={result.algorithm} seed={result.seed_used}")
            print(
                f"waypoints={m.n_waypoints} length={m.path_length:.4f} "
                f"nodes={m.n_nodes} iters={m.n_iterations} time_ms={m.time_ms:.1f}"
            )
            print(f"message={m.message}")
            if result.path:
                print("path_q:")
                for wp in result.path:
                    print(" ", ", ".join(f"{v:.4f}" for v in wp.q))
        return 0 if result.success else 3

    return 1


if __name__ == "__main__":
    raise SystemExit(main())