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
    web.add_argument("--config", "-c", type=Path, default=None, help="case dir to load")

    desk = sub.add_parser("desktop", help="Start desktop shell (browser or PyQt)")
    desk.add_argument("--host", default="127.0.0.1")
    desk.add_argument("--port", type=int, default=7050)
    desk.add_argument("--ui", action="store_true", help="PyQt WebEngine window")
    desk.add_argument("--no-ui", action="store_true", help="system browser only")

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
        from arm_planner.web.deps import get_service, set_service
        from arm_planner.web.server import create_app
        import uvicorn

        set_service(svc)
        if args.config:
            svc.load_case_dir(args.config)
        elif not args.no_examples:
            from arm_planner.paths import read_last_profile_id

            ex = examples_dir()
            last = read_last_profile_id() or "demo_6r"
            if last == "elite_cs66":
                case = ex / "cs66"
                svc.load_examples_bundle(
                    case / "robot_cs66.yaml",
                    case / "scene_cs66.yaml",
                    case / "plan_defaults.yaml",
                    profile_id="elite_cs66",
                )
            else:
                svc.load_examples_bundle(
                    ex / "robot_dh_6r.yaml",
                    ex / "scene_table.yaml",
                    ex / "plan_defaults.yaml",
                    profile_id="demo_6r",
                )
        print(f"[arm-planner] GUI     http://{args.host}:{args.port}/")
        print(f"[arm-planner] Swagger http://{args.host}:{args.port}/docs")
        print(f"[arm-planner] API     http://{args.host}:{args.port}/api")
        app = create_app(svc)
        from arm_planner.runtime.shutdown import bind, install_signal_handlers

        install_signal_handlers()
        config = uvicorn.Config(app, host=args.host, port=args.port, log_level="info")
        server = uvicorn.Server(config)
        bind(server=server, on_stop=svc.request_cancel)
        server.run()
        return 0

    if args.cmd == "desktop":
        from arm_planner.desktop_entry import run_desktop

        use_ui = not args.no_ui
        if args.ui:
            use_ui = True
        return run_desktop(host=args.host, port=args.port, use_ui=use_ui)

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