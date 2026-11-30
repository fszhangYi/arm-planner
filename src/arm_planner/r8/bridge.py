"""Safe, enumerated R8 command builder + runner (no free-form shell)."""

from __future__ import annotations

import os
import signal
import subprocess
import threading
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Optional


ACTIONS = ("launch", "stop", "plan", "compare", "status")


def _repo_root() -> Path:
    # .../arm-planner/src/arm_planner/r8/bridge.py → arm-planner
    return Path(__file__).resolve().parents[3]


def default_workspace() -> Path:
    env = (os.environ.get("EC616_MOVEIT_WS") or "").strip()
    if env:
        return Path(env).expanduser().resolve()
    sibling = _repo_root().parent / "ec616_moveit_ws"
    if sibling.is_dir():
        return sibling.resolve()
    return sibling


def _foxy_prefix() -> Path:
    return Path(os.environ.get("ROS_FOXY_PREFIX") or "/opt/ros/foxy")


def _system_python() -> str:
    return os.environ.get("EC616_R8_PYTHON") or "/usr/bin/python3"


def _safe_path_env() -> dict[str, str]:
    """Minimal env: system Python first, no conda, ROS Foxy on PATH."""
    env = os.environ.copy()
    # Drop conda activation leftovers that break rclpy
    for k in list(env):
        if k.startswith("CONDA_") or k in ("PYTHONHOME", "PYTHONPATH"):
            # Keep PYTHONPATH empty for ROS child; ROS setup will set what it needs
            if k == "PYTHONPATH":
                env.pop(k, None)
            elif k.startswith("CONDA_") or k == "PYTHONHOME":
                env.pop(k, None)
    foxy_bin = str(_foxy_prefix() / "bin")
    env["PATH"] = f"/usr/bin:/bin:/usr/sbin:/sbin:{foxy_bin}"
    env["HOME"] = env.get("HOME") or str(Path.home())
    return env


@dataclass
class R8JobResult:
    ok: bool
    action: str
    command: str
    returncode: Optional[int] = None
    stdout: str = ""
    stderr: str = ""
    elapsed_s: float = 0.0
    detail: dict[str, Any] = field(default_factory=dict)


class R8Bridge:
    def __init__(self) -> None:
        self._lock = threading.RLock()
        self._launch_proc: Optional[subprocess.Popen] = None
        self._workspace = default_workspace()

    @property
    def workspace(self) -> Path:
        return self._workspace

    def set_workspace(self, path: str | Path) -> Path:
        p = Path(path).expanduser().resolve()
        self._workspace = p
        return p

    def workspace_ok(self) -> bool:
        ws = self._workspace
        return (ws / "install" / "setup.bash").is_file() or (
            ws / "src" / "ec616_moveit_config"
        ).is_dir()

    def _setup_snippet(self) -> str:
        ws = str(self._workspace)
        return (
            "conda deactivate 2>/dev/null || true; "
            "hash -r; "
            f"source {_foxy_prefix()}/setup.bash; "
            f"source {ws}/install/setup.bash"
        )

    def build_command(
        self,
        action: str,
        *,
        planning_time: float = 10.0,
        out_path: str = "/tmp/ec616_r5_moveit.json",
        planner_base: str = "http://127.0.0.1:7050",
        use_rviz: bool = False,
        planner_id: str = "RRTConnectkConfigDefault",
        compare_out: str = "/tmp/ec616_r8_compare.json",
    ) -> str:
        if action not in ACTIONS:
            raise ValueError(f"unknown action: {action}")
        setup = self._setup_snippet()
        rviz = "true" if use_rviz else "false"
        if action == "status":
            return (
                "set +u; "
                f"source {_foxy_prefix()}/setup.bash; "
                f"source {self._workspace}/install/setup.bash; "
                "ros2 service list 2>/dev/null | grep -E 'plan_kinematic_path|apply_planning_scene' || true"
            )
        if action == "launch":
            return (
                "set +u; "
                f"source {_foxy_prefix()}/setup.bash; "
                f"source {self._workspace}/install/setup.bash; "
                f"ros2 launch ec616_moveit_config demo.launch.py use_rviz:={rviz}"
            )
        if action == "stop":
            return (
                "pkill -f 'ec616_moveit_config/demo.launch' 2>/dev/null || true; "
                "pkill -f '/move_group' 2>/dev/null || true; "
                "echo stopped"
            )
        if action == "plan":
            # Wrapper already sources Foxy + workspace (avoid double-source + set -u clash)
            wrap = (
                f"{self._workspace}/install/ec616_moveit_config/lib/"
                "ec616_moveit_config/run_plan_r5_demo.sh"
            )
            src_wrap = (
                f"{self._workspace}/src/ec616_moveit_config/scripts/run_plan_r5_demo.sh"
            )
            script = wrap if Path(wrap).is_file() else src_wrap
            return (
                f"bash {script} --planning-time {float(planning_time):g} "
                f"--planner {planner_id} --out {out_path}"
            )
        if action == "compare":
            wrap = (
                f"{self._workspace}/install/ec616_moveit_config/lib/"
                "ec616_moveit_config/run_compare_with_arm_planner.sh"
            )
            src_wrap = (
                f"{self._workspace}/src/ec616_moveit_config/scripts/"
                "run_compare_with_arm_planner.sh"
            )
            script = wrap if Path(wrap).is_file() else src_wrap
            return (
                f"bash {script} --planner-base {planner_base} "
                f"--planning-time {float(planning_time):g} "
                f"--planner {planner_id} --out {compare_out}"
            )
        raise ValueError(action)

    def _ros_services_up(self) -> bool:
        cmd = self.build_command("status")
        try:
            proc = subprocess.run(
                ["bash", "-lc", cmd],
                capture_output=True,
                text=True,
                timeout=20,
                env=_safe_path_env(),
            )
            out = (proc.stdout or "") + (proc.stderr or "")
            return "plan_kinematic_path" in out
        except Exception:
            return False

    def status(self) -> dict[str, Any]:
        with self._lock:
            launch_alive = bool(
                self._launch_proc is not None and self._launch_proc.poll() is None
            )
        services = self._ros_services_up()
        return {
            "ok": True,
            "workspace": str(self._workspace),
            "workspace_ok": self.workspace_ok(),
            "foxy_prefix": str(_foxy_prefix()),
            "system_python": _system_python(),
            "launch_managed": launch_alive,
            "launch_pid": (
                self._launch_proc.pid
                if launch_alive and self._launch_proc is not None
                else None
            ),
            "move_group_services": services,
            "actions": list(ACTIONS),
            "hint": (
                "先「启动 move_group」，再「规划」或「对照」。"
                "需本机已安装 ROS2 Foxy + 已 colcon build 的 ec616_moveit_ws。"
            ),
        }

    def preview(self, action: str, **kwargs: Any) -> dict[str, Any]:
        cmd = self.build_command(action, **kwargs)
        return {
            "ok": True,
            "action": action,
            "command": cmd,
            "workspace": str(self._workspace),
            "workspace_ok": self.workspace_ok(),
        }

    def run(self, action: str, **kwargs: Any) -> R8JobResult:
        if action == "status":
            st = self.status()
            return R8JobResult(
                ok=True,
                action=action,
                command=self.build_command("status"),
                returncode=0,
                stdout="",
                detail=st,
            )
        if action == "launch":
            return self._run_launch(**kwargs)
        if action == "stop":
            return self._run_stop()
        if action in ("plan", "compare"):
            return self._run_oneshot(action, **kwargs)
        raise ValueError(f"unknown action: {action}")

    def _run_launch(self, **kwargs: Any) -> R8JobResult:
        cmd = self.build_command("launch", **kwargs)
        with self._lock:
            if self._launch_proc is not None and self._launch_proc.poll() is None:
                return R8JobResult(
                    ok=True,
                    action="launch",
                    command=cmd,
                    returncode=0,
                    stdout="move_group already running (managed)",
                    detail={"pid": self._launch_proc.pid, "already": True},
                )
            # If external move_group already serves, don't double-launch
            if self._ros_services_up():
                return R8JobResult(
                    ok=True,
                    action="launch",
                    command=cmd,
                    returncode=0,
                    stdout="move_group services already available (external)",
                    detail={"already": True, "external": True},
                )
            env = _safe_path_env()
            t0 = time.time()
            proc = subprocess.Popen(
                ["bash", "-lc", cmd],
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                text=True,
                env=env,
                start_new_session=True,
            )
            self._launch_proc = proc

        # Wait briefly for services
        ready = False
        deadline = time.time() + 45.0
        while time.time() < deadline:
            if proc.poll() is not None:
                out = ""
                try:
                    out = proc.stdout.read() if proc.stdout else ""
                except Exception:
                    out = ""
                return R8JobResult(
                    ok=False,
                    action="launch",
                    command=cmd,
                    returncode=proc.returncode,
                    stdout=out[-8000:] if out else "",
                    elapsed_s=time.time() - t0,
                    detail={"error": "launch_exited_early"},
                )
            if self._ros_services_up():
                ready = True
                break
            time.sleep(1.0)

        return R8JobResult(
            ok=ready,
            action="launch",
            command=cmd,
            returncode=None if ready else -1,
            stdout="move_group services ready" if ready else "timeout waiting for services",
            elapsed_s=time.time() - t0,
            detail={"pid": proc.pid, "services_ready": ready},
        )

    def _run_stop(self) -> R8JobResult:
        cmd = self.build_command("stop")
        t0 = time.time()
        with self._lock:
            proc = self._launch_proc
            self._launch_proc = None
        if proc is not None and proc.poll() is None:
            try:
                os.killpg(proc.pid, signal.SIGTERM)
            except Exception:
                try:
                    proc.terminate()
                except Exception:
                    pass
            try:
                proc.wait(timeout=8)
            except Exception:
                try:
                    os.killpg(proc.pid, signal.SIGKILL)
                except Exception:
                    pass
        # Also sweep external leftovers
        sweep = subprocess.run(
            ["bash", "-lc", cmd],
            capture_output=True,
            text=True,
            timeout=15,
            env=_safe_path_env(),
        )
        return R8JobResult(
            ok=True,
            action="stop",
            command=cmd,
            returncode=sweep.returncode,
            stdout=(sweep.stdout or "")[-4000:],
            stderr=(sweep.stderr or "")[-2000:],
            elapsed_s=time.time() - t0,
            detail={"swept": True},
        )

    def _run_oneshot(self, action: str, **kwargs: Any) -> R8JobResult:
        cmd = self.build_command(action, **kwargs)
        timeout = float(kwargs.get("timeout_s") or (120 if action == "compare" else 90))
        t0 = time.time()
        try:
            proc = subprocess.run(
                ["bash", "-lc", cmd],
                capture_output=True,
                text=True,
                timeout=timeout,
                env=_safe_path_env(),
            )
        except subprocess.TimeoutExpired as e:
            return R8JobResult(
                ok=False,
                action=action,
                command=cmd,
                returncode=-6,
                stdout=(e.stdout or "")[-8000:] if isinstance(e.stdout, str) else "",
                stderr="TIMED_OUT",
                elapsed_s=time.time() - t0,
                detail={"error": "TIMED_OUT"},
            )
        out = (proc.stdout or "")[-12000:]
        err = (proc.stderr or "")[-4000:]
        detail = self._extract_viz_payload(action, kwargs, out, proc.returncode == 0)
        return R8JobResult(
            ok=proc.returncode == 0,
            action=action,
            command=cmd,
            returncode=proc.returncode,
            stdout=out,
            stderr=err,
            elapsed_s=time.time() - t0,
            detail=detail,
        )

    @staticmethod
    def _load_json_file(path: str | Path) -> Optional[dict[str, Any]]:
        try:
            p = Path(path)
            if not p.is_file():
                return None
            import json

            data = json.loads(p.read_text(encoding="utf-8"))
            return data if isinstance(data, dict) else None
        except Exception:
            return None

    @staticmethod
    def _path_from_obj(obj: Any) -> list[list[float]]:
        if not isinstance(obj, dict):
            return []
        path = obj.get("path")
        if isinstance(path, list) and path and isinstance(path[0], (list, tuple)):
            return [[float(x) for x in row] for row in path]
        return []

    def _extract_viz_payload(
        self,
        action: str,
        kwargs: dict[str, Any],
        stdout: str,
        ok: bool,
    ) -> dict[str, Any]:
        """Attach joint paths for GUI 3D overlay (plan / compare)."""
        import json

        detail: dict[str, Any] = {}
        if action == "plan":
            data = self._load_json_file(kwargs.get("out_path") or "")
            if data is None:
                # fall back: last JSON object in stdout
                try:
                    i = stdout.rfind("{")
                    if i >= 0:
                        data = json.loads(stdout[i:])
                except Exception:
                    data = None
            path = self._path_from_obj(data) if data else []
            detail["viz"] = {
                "source": "r8_moveit",
                "label": "R8 MoveIt",
                "ok": bool(ok and path),
                "path": path,
                "n_waypoints": len(path),
                "start_q": (data or {}).get("start_q"),
                "goal_q": (data or {}).get("goal_q"),
                "planner_id": (data or {}).get("planner_id"),
                "color": 0xC084FC,
            }
            return detail

        if action == "compare":
            compare_out = kwargs.get("compare_out") or "/tmp/ec616_r8_compare.json"
            report = self._load_json_file(compare_out)
            moveit_path: list[list[float]] = []
            arm_path: list[list[float]] = []
            if report:
                mv = report.get("moveit") if isinstance(report.get("moveit"), dict) else {}
                ap = report.get("arm_planner") if isinstance(report.get("arm_planner"), dict) else {}
                moveit_path = self._path_from_obj(mv)
                arm_path = self._path_from_obj(ap)
            # Sidecar from compare script
            if not moveit_path:
                side = self._load_json_file(str(Path(compare_out).with_suffix(".moveit.json")))
                moveit_path = self._path_from_obj(side)
            layers = []
            if arm_path:
                layers.append(
                    {
                        "id": "r8_arm",
                        "label": "Arm Planner bi_rrt",
                        "path": arm_path,
                        "color": 0x3DD6C6,
                        "style": "dashed",
                    }
                )
            if moveit_path:
                layers.append(
                    {
                        "id": "r8_moveit",
                        "label": "R8 MoveIt",
                        "path": moveit_path,
                        "color": 0xC084FC,
                        "style": "solid",
                    }
                )
            detail["viz"] = {
                "source": "r8_compare",
                "ok": bool(layers),
                "layers": layers,
                "activate": "r8_moveit" if moveit_path else ("r8_arm" if arm_path else None),
            }
            return detail

        return detail


_BRIDGE: Optional[R8Bridge] = None
_BRIDGE_LOCK = threading.Lock()


def get_r8_bridge() -> R8Bridge:
    global _BRIDGE
    with _BRIDGE_LOCK:
        if _BRIDGE is None:
            _BRIDGE = R8Bridge()
        return _BRIDGE
