"""Safe, enumerated R8 command builder + runner (no free-form shell)."""

from __future__ import annotations

import json
import os
import signal
import subprocess
import threading
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Optional


ACTIONS = ("launch", "stop", "plan", "compare", "sync", "status", "pull_path")
DEFAULT_REQUEST_PATH = "/tmp/ec616_r8_request.json"
DEFAULT_LATCHED_PATH = "/tmp/ec616_last_display_path.json"
# elite_ec616 defaults (same as robot_ec616.yaml viz.*)
DEFAULT_JOINT_OFFSET_RAD = [
    0.0,
    -1.5707963267948966,
    0.0,
    -1.5707963267948966,
    3.141592653589793,
    0.0,
]
DEFAULT_JOINT_SIGNS = [1.0, 1.0, 1.0, 1.0, 1.0, 1.0]


def _urdf_to_machine(
    q: list[float],
    offsets: list[float],
    signs: list[float],
) -> list[float]:
    """RViz URDF → frontend / DH: q_machine = sign * q_urdf + offset."""
    out: list[float] = []
    for i, qi in enumerate(q[:6]):
        off = float(offsets[i]) if i < len(offsets) else 0.0
        sign = float(signs[i]) if i < len(signs) else 1.0
        out.append(sign * float(qi) + off)
    return out


def _path_urdf_to_machine(
    path: list[list[float]],
    offsets: list[float],
    signs: list[float],
) -> list[list[float]]:
    return [_urdf_to_machine(row, offsets, signs) for row in path]


def _viz_offsets_signs(viz: Any) -> tuple[list[float], list[float]]:
    offsets = list(DEFAULT_JOINT_OFFSET_RAD)
    signs = list(DEFAULT_JOINT_SIGNS)
    if isinstance(viz, dict):
        raw_o = viz.get("joint_offset_rad")
        raw_s = viz.get("joint_signs")
        if isinstance(raw_o, (list, tuple)) and len(raw_o) >= 6:
            offsets = [float(x) for x in raw_o[:6]]
        if isinstance(raw_s, (list, tuple)) and len(raw_s) >= 6:
            signs = [float(x) for x in raw_s[:6]]
    return offsets, signs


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
    """Minimal env: system Python first, no conda, ROS Foxy on PATH + DISPLAY for RViz."""
    env = os.environ.copy()
    for k in list(env):
        if k.startswith("CONDA_") or k in ("PYTHONHOME", "PYTHONPATH"):
            if k == "PYTHONPATH":
                env.pop(k, None)
            elif k.startswith("CONDA_") or k == "PYTHONHOME":
                env.pop(k, None)
    foxy_bin = str(_foxy_prefix() / "bin")
    env["PATH"] = f"/usr/bin:/bin:/usr/sbin:/sbin:{foxy_bin}"
    env["HOME"] = env.get("HOME") or str(Path.home())
    # AutoDL / desktop: RViz needs an X display
    env["DISPLAY"] = (env.get("DISPLAY") or os.environ.get("DISPLAY") or ":0").strip() or ":0"
    env.setdefault("QT_QPA_PLATFORM", "xcb")
    env.setdefault("LIBGL_ALWAYS_SOFTWARE", os.environ.get("LIBGL_ALWAYS_SOFTWARE", "0"))
    return env


def _pgrep(pattern: str) -> bool:
    try:
        proc = subprocess.run(
            ["pgrep", "-f", pattern],
            capture_output=True,
            text=True,
            timeout=5,
        )
        return proc.returncode == 0 and bool((proc.stdout or "").strip())
    except Exception:
        return False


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
        self._rviz_proc: Optional[subprocess.Popen] = None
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

    @staticmethod
    def _request_path(kwargs: dict[str, Any]) -> str:
        return str(kwargs.get("request_path") or DEFAULT_REQUEST_PATH)

    def write_request_file(self, kwargs: dict[str, Any]) -> Optional[str]:
        """Persist start/goal/obstacles/viz for plan/compare/sync. Returns path or None."""
        start = kwargs.get("start")
        goal = kwargs.get("goal")
        obstacles = kwargs.get("obstacles")
        viz = kwargs.get("viz")
        motion_plan = kwargs.get("motion_plan")
        if (
            start is None
            and goal is None
            and obstacles is None
            and viz is None
            and not isinstance(motion_plan, dict)
        ):
            return None
        path = self._request_path(kwargs)
        payload: dict[str, Any] = {}
        if isinstance(start, (list, tuple)):
            payload["start"] = [float(x) for x in start]
        if isinstance(goal, (list, tuple)):
            payload["goal"] = [float(x) for x in goal]
        if obstacles is not None:
            payload["obstacles"] = obstacles if isinstance(obstacles, list) else []
        # Frontend Three.js: q_urdf = sign * (q_machine - offset); RViz must use q_urdf.
        if isinstance(viz, dict):
            payload["viz"] = {
                "joint_offset_rad": [float(x) for x in (viz.get("joint_offset_rad") or [])],
                "joint_signs": [float(x) for x in (viz.get("joint_signs") or [])],
                "mirror_y": bool(viz.get("mirror_y", False)),
                "joint_names": list(viz.get("joint_names") or []),
            }
        if isinstance(motion_plan, dict) and motion_plan:
            payload["motion_plan"] = motion_plan
            if motion_plan.get("skip_scene"):
                payload["skip_scene"] = True
        Path(path).write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")
        kwargs["request_path"] = path
        return path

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
        request_path: Optional[str] = None,
        **_extra: Any,
    ) -> str:
        if action not in ACTIONS:
            raise ValueError(f"unknown action: {action}")
        rviz = "true" if use_rviz else "false"
        req = f" --request {request_path}" if request_path else ""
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
                f"export DISPLAY=${{DISPLAY:-:0}}; "
                f"source {_foxy_prefix()}/setup.bash; "
                f"source {self._workspace}/install/setup.bash; "
                f"ros2 launch ec616_moveit_config demo.launch.py use_rviz:={rviz}"
            )
        if action == "stop":
            # Preview-only text; actual stop kills by PID in _run_stop (avoids pkill self-match)
            return (
                "stop: kill ros2 launch ec616_moveit_config demo.launch.py / "
                "moveit_ros_move_group/move_group / lib/rviz2/rviz2"
            )
        if action == "sync":
            wrap = (
                f"{self._workspace}/install/ec616_moveit_config/lib/"
                "ec616_moveit_config/run_sync_from_planner.sh"
            )
            src_wrap = (
                f"{self._workspace}/src/ec616_moveit_config/scripts/"
                "run_sync_from_planner.sh"
            )
            script = src_wrap if Path(src_wrap).is_file() else wrap
            req_path = request_path or DEFAULT_REQUEST_PATH
            return f'bash {script} --request {req_path}'
        if action == "pull_path":
            latch = str(_extra.get("latched_path") or DEFAULT_LATCHED_PATH)
            # Prefer latched JSON from ec616_path_latch; fall back to one-shot topic echo.
            return (
                "set +u; "
                f"source {_foxy_prefix()}/setup.bash; "
                f"source {self._workspace}/install/setup.bash; "
                f"LATCH={latch}; "
                'if [ -f "$LATCH" ]; then echo "LATCH_FILE=$LATCH"; cat "$LATCH"; '
                'else '
                'timeout 6 ros2 topic echo /display_planned_path --once > /tmp/ec616_display_path_echo.txt 2>/dev/null || true; '
                'echo "LATCH_FILE="; echo "{}"; '
                'fi'
            )
        if action == "plan":
            wrap = (
                f"{self._workspace}/install/ec616_moveit_config/lib/"
                "ec616_moveit_config/run_plan_r5_demo.sh"
            )
            src_wrap = (
                f"{self._workspace}/src/ec616_moveit_config/scripts/run_plan_r5_demo.sh"
            )
            # Prefer source wrapper during iteration (same flags; picks sibling .py)
            script = src_wrap if Path(src_wrap).is_file() else wrap
            if Path(wrap).is_file() and not Path(src_wrap).is_file():
                script = wrap
            return (
                f"bash {script} --planning-time {float(planning_time):g} "
                f"--planner {planner_id} --out {out_path}{req}"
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
            script = src_wrap if Path(src_wrap).is_file() else wrap
            return (
                f"bash {script} --planner-base {planner_base} "
                f"--planning-time {float(planning_time):g} "
                f"--planner {planner_id} --out {compare_out}{req}"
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

    @staticmethod
    def _rviz_running() -> bool:
        return _pgrep("/rviz2") or _pgrep(" rviz2")

    @staticmethod
    def _move_group_running() -> bool:
        return _pgrep("moveit_ros_move_group/move_group") or _pgrep(
            "/move_group --ros-args"
        )

    def status(self) -> dict[str, Any]:
        with self._lock:
            launch_alive = bool(
                self._launch_proc is not None and self._launch_proc.poll() is None
            )
        services = self._ros_services_up() and self._move_group_running()
        display = (os.environ.get("DISPLAY") or "").strip() or ":0"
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
            "move_group_running": self._move_group_running(),
            "rviz_running": self._rviz_running(),
            "display": display,
            "actions": list(ACTIONS),
            "hint": (
                "启动 RViz 后会自动把前端起点/终点/场景推到 MoveIt；"
                "也可点「同步到 RViz」。规划/对照同样带同步。"
                "「同步 RViz 结果」读取 /display_planned_path 锁存，画到 MoveIt 图层。"
                "需本机 ROS2 Foxy + 已 build 的 ec616_moveit_ws，且 DISPLAY 可用。"
            ),
        }

    def preview(self, action: str, **kwargs: Any) -> dict[str, Any]:
        if action in ("plan", "compare", "sync", "launch"):
            self.write_request_file(kwargs)
        cmd = self.build_command(action, **kwargs)
        return {
            "ok": True,
            "action": action,
            "command": cmd,
            "workspace": str(self._workspace),
            "workspace_ok": self.workspace_ok(),
            "request_path": kwargs.get("request_path"),
            "synced": {
                "start": kwargs.get("start"),
                "goal": kwargs.get("goal"),
                "n_obstacles": len(kwargs["obstacles"])
                if isinstance(kwargs.get("obstacles"), list)
                else None,
            },
        }

    def run(self, action: str, **kwargs: Any) -> R8JobResult:
        if action == "status":
            st = self.status()
            return R8JobResult(
                ok=True,
                action=action,
                command=self.build_command("status"),
                returncode=0,
                stdout=json.dumps(st, indent=2),
                detail=st,
            )
        if action == "launch":
            result = self._run_launch(**kwargs)
            # After move_group/RViz is up, push frontend start/goal/scene.
            # Do it twice: once immediately, once after RViz finishes subscribing.
            if result.ok and (
                kwargs.get("start") is not None
                or kwargs.get("goal") is not None
                or kwargs.get("obstacles") is not None
            ):
                sync = self._run_oneshot("sync", **kwargs)
                time.sleep(2.0)
                sync2 = self._run_oneshot("sync", **kwargs)
                result.detail = dict(result.detail or {})
                result.detail["auto_sync"] = {
                    "ok": bool(sync.ok and sync2.ok),
                    "returncode": sync2.returncode if sync.ok else sync.returncode,
                    "stdout": (sync2.stdout or sync.stdout or "")[-2000:],
                    "stderr": (sync2.stderr or sync.stderr or "")[-1000:],
                    "pass1_ok": sync.ok,
                    "pass2_ok": sync2.ok,
                }
                if sync.ok and sync2.ok:
                    result.stdout = (
                        (result.stdout or "")
                        + "\nauto-sync: ok — frontend start/goal/scene → MoveIt/RViz"
                    )
                else:
                    result.stdout = (
                        (result.stdout or "")
                        + "\nauto-sync failed — use 「同步到 RViz」 button"
                    )
            return result
        if action == "stop":
            return self._run_stop()
        if action == "pull_path":
            return self._run_pull_path(**kwargs)
        if action in ("plan", "compare", "sync"):
            return self._run_oneshot(action, **kwargs)
        raise ValueError(f"unknown action: {action}")

    def _run_pull_path(self, **kwargs: Any) -> R8JobResult:
        """Load latched RViz/MoveIt DisplayTrajectory path for the frontend MoveIt layer.

        DisplayTrajectory is URDF joint space; path_fk expects machine q, so convert
        with the same offset/sign used by sync (q_machine = sign * q_urdf + offset).
        Fallback plan JSON from plan_r5_demo is already machine-space — leave as-is.
        """
        latch = Path(str(kwargs.get("latched_path") or DEFAULT_LATCHED_PATH))
        t0 = time.time()
        cmd = self.build_command("pull_path", **kwargs)
        data = self._load_json_file(latch)
        # If latch is stale-empty, try a brief topic echo via shell helper.
        if not data or not self._path_from_obj(data):
            try:
                proc = subprocess.run(
                    ["bash", "-lc", cmd],
                    capture_output=True,
                    text=True,
                    timeout=float(kwargs.get("timeout_s") or 20),
                    env=_safe_path_env(),
                )
                out = proc.stdout or ""
                # Prefer JSON body after optional LATCH_FILE line
                brace = out.find("{")
                if brace >= 0:
                    try:
                        data = json.loads(out[brace:])
                    except Exception:
                        data = data
            except Exception as exc:
                return R8JobResult(
                    ok=False,
                    action="pull_path",
                    command=cmd,
                    returncode=-1,
                    stdout="",
                    stderr=str(exc),
                    elapsed_s=time.time() - t0,
                    detail={"error": "PULL_FAILED"},
                )
        path = self._path_from_obj(data) if data else []
        source = "rviz_display_planned_path"
        q_space = str((data or {}).get("q_space") or "").lower() if isinstance(data, dict) else ""
        # Also accept plan out_path as fallback (R8 plan button result — already machine)
        if not path:
            plan_data = self._load_json_file(
                kwargs.get("out_path") or "/tmp/ec616_r5_moveit.json"
            )
            path = self._path_from_obj(plan_data)
            if path:
                data = plan_data
                source = "r8_plan_fallback"
                q_space = str((plan_data or {}).get("q_space") or "machine").lower()

        offsets, signs = _viz_offsets_signs(kwargs.get("viz"))
        path_urdf: list[list[float]] = []
        converted = False
        # Latch / DisplayTrajectory → URDF; convert unless explicitly machine.
        need_convert = bool(path) and (
            source == "rviz_display_planned_path"
            or q_space == "urdf"
            or (
                isinstance(data, dict)
                and str(data.get("source") or "") == "display_planned_path"
            )
        )
        if need_convert and q_space != "machine":
            path_urdf = [list(row) for row in path]
            path = _path_urdf_to_machine(path, offsets, signs)
            converted = True
            q_space = "machine"

        ok = bool(path)
        viz = {
            "source": source,
            "label": "RViz / MoveIt",
            "ok": ok,
            "path": path,
            "n_waypoints": len(path),
            "color": 0xC084FC,
            "layer": "moveit",
            "latched_path": str(latch),
            "t": (data or {}).get("t") if isinstance(data, dict) else None,
            "q_space": q_space or ("machine" if ok else None),
            "converted_from_urdf": converted,
            "viz_calib": {
                "joint_offset_rad": offsets,
                "joint_signs": signs,
                "formula": "q_machine=sign*q_urdf+offset",
            },
        }
        if path_urdf:
            viz["path_urdf_n"] = len(path_urdf)
        return R8JobResult(
            ok=ok,
            action="pull_path",
            command=cmd,
            returncode=0 if ok else 1,
            stdout=json.dumps(
                {
                    "ok": ok,
                    "n_waypoints": len(path),
                    "latched": str(latch),
                    "q_space": q_space or None,
                    "converted_from_urdf": converted,
                },
                indent=2,
            ),
            stderr="" if ok else "NO_LATCHED_PATH — Plan once in RViz MotionPlanning, then retry",
            elapsed_s=time.time() - t0,
            detail={"viz": viz},
        )

    def _rviz_config_path(self) -> Path:
        """Prefer installed share, fall back to source tree."""
        share = (
            Path(self._workspace)
            / "install"
            / "ec616_moveit_config"
            / "share"
            / "ec616_moveit_config"
            / "launch"
            / "moveit.rviz"
        )
        src = (
            Path(self._workspace)
            / "src"
            / "ec616_moveit_config"
            / "launch"
            / "moveit.rviz"
        )
        if share.is_file() and share.stat().st_size > 0:
            return share
        return src

    def _spawn_rviz_sidecar(self, cmd_note: str) -> R8JobResult:
        """Start rviz2 against an already-running move_group."""
        if self._rviz_running():
            return R8JobResult(
                ok=True,
                action="launch",
                command=cmd_note,
                returncode=0,
                stdout="move_group already up; RViz already running",
                detail={"already": True, "rviz": True},
            )
        env = _safe_path_env()
        cfg = self._rviz_config_path()
        cfg_arg = f' -d "{cfg}"' if cfg.is_file() and cfg.stat().st_size > 0 else ""
        launch_cmd = (
            "set +u; "
            f"export DISPLAY={env['DISPLAY']}; "
            f"source {_foxy_prefix()}/setup.bash; "
            f"source {self._workspace}/install/setup.bash; "
            f"rviz2{cfg_arg}"
        )
        t0 = time.time()
        proc = subprocess.Popen(
            ["bash", "-lc", launch_cmd],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            env=env,
            start_new_session=True,
        )
        with self._lock:
            self._rviz_proc = proc
        time.sleep(1.5)
        alive = proc.poll() is None
        running = self._rviz_running()
        return R8JobResult(
            ok=bool(alive or running),
            action="launch",
            command=launch_cmd,
            returncode=None if alive else proc.returncode,
            stdout=(
                f"move_group already up; spawned RViz sidecar (DISPLAY={env['DISPLAY']})"
                if alive or running
                else "failed to spawn RViz — check DISPLAY / GPU / X11"
            ),
            elapsed_s=time.time() - t0,
            detail={
                "sidecar_rviz": True,
                "pid": proc.pid,
                "display": env["DISPLAY"],
                "rviz_running": running,
            },
        )

    def _run_launch(self, **kwargs: Any) -> R8JobResult:
        use_rviz = bool(kwargs.get("use_rviz"))
        force = bool(kwargs.get("force_relaunch"))
        cmd = self.build_command("launch", **kwargs)

        with self._lock:
            managed = bool(self._launch_proc is not None and self._launch_proc.poll() is None)

        if managed and not force and self._move_group_running():
            if use_rviz and not self._rviz_running():
                return self._spawn_rviz_sidecar(cmd)
            return R8JobResult(
                ok=True,
                action="launch",
                command=cmd,
                returncode=0,
                stdout="move_group already running (managed)",
                detail={
                    "pid": self._launch_proc.pid if self._launch_proc else None,
                    "already": True,
                    "rviz_running": self._rviz_running(),
                },
            )

        # Require a live move_group process — DDS service ghosts are not enough.
        stack_up = self._ros_services_up() and self._move_group_running()
        if stack_up and not force:
            if use_rviz and not self._rviz_running():
                return self._spawn_rviz_sidecar(cmd)
            return R8JobResult(
                ok=True,
                action="launch",
                command=cmd,
                returncode=0,
                stdout="move_group services already available (external)",
                detail={
                    "already": True,
                    "external": True,
                    "rviz_running": self._rviz_running(),
                },
            )

        # Clean duplicates / forced restart
        self._run_stop()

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
        with self._lock:
            self._launch_proc = proc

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
                    detail={
                        "error": "launch_exited_early",
                        "display": env.get("DISPLAY"),
                        "hint": "若勾选了 RViz，确认 DISPLAY 可用（AutoDL 常见 :0 / VNC）",
                    },
                )
            if self._ros_services_up() and self._move_group_running():
                ready = True
                break
            time.sleep(1.0)

        rviz_ok = (not use_rviz) or self._rviz_running()
        return R8JobResult(
            ok=ready,
            action="launch",
            command=cmd,
            returncode=None if ready else -1,
            stdout=(
                "move_group services ready"
                + ("" if rviz_ok or not use_rviz else " (RViz not detected yet)")
                if ready
                else "timeout waiting for services"
            ),
            elapsed_s=time.time() - t0,
            detail={
                "pid": proc.pid,
                "services_ready": ready,
                "use_rviz": use_rviz,
                "rviz_running": self._rviz_running(),
                "display": env.get("DISPLAY"),
            },
        )

    @staticmethod
    def _cmdline(pid: int) -> str:
        try:
            return Path(f"/proc/{pid}/cmdline").read_bytes().replace(b"\x00", b" ").decode(
                "utf-8", "ignore"
            )
        except Exception:
            return ""

    def _pids_matching(self, substrings: list[str]) -> list[int]:
        """Match process cmdlines; never returns our own PID."""
        me = os.getpid()
        found: list[int] = []
        try:
            for entry in Path("/proc").iterdir():
                if not entry.name.isdigit():
                    continue
                pid = int(entry.name)
                if pid == me:
                    continue
                cmd = self._cmdline(pid)
                if not cmd:
                    continue
                if any(s in cmd for s in substrings):
                    found.append(pid)
        except Exception:
            pass
        return found

    def _kill_pids(self, pids: list[int], sig: int = signal.SIGTERM) -> list[int]:
        killed: list[int] = []
        for pid in pids:
            try:
                os.kill(pid, sig)
                killed.append(pid)
            except ProcessLookupError:
                pass
            except Exception:
                try:
                    os.killpg(pid, sig)
                    killed.append(pid)
                except Exception:
                    pass
        return killed

    def _run_stop(self) -> R8JobResult:
        cmd = self.build_command("stop")
        t0 = time.time()
        with self._lock:
            proc = self._launch_proc
            rviz = self._rviz_proc
            self._launch_proc = None
            self._rviz_proc = None
        for p in (proc, rviz):
            if p is not None and p.poll() is None:
                try:
                    os.killpg(p.pid, signal.SIGTERM)
                except Exception:
                    try:
                        p.terminate()
                    except Exception:
                        pass
                try:
                    p.wait(timeout=8)
                except Exception:
                    try:
                        os.killpg(p.pid, signal.SIGKILL)
                    except Exception:
                        pass
        # Sweep leftovers by PID (pkill -f self-matches bash -lc and was killing the stopper).
        # Also kill orphaned children from previous launches (RSP / joint bridge / static TF),
        # otherwise duplicate /joint_states publishers fight and RViz pose/scene look stale.
        needles = [
            "ros2 launch ec616_moveit_config demo.launch",
            "moveit_ros_move_group/move_group",
            "lib/rviz2/rviz2",
            "rviz2 -d",
            "ec616_joint_state_bridge",
            "ec616_sync_from_planner",
            "ec616_plan_r5_demo",
            "__node:=world_to_base",
            "__node:=robot_state_publisher",
            "__node:=joint_state_publisher",
            "__node:=ec616_joint_state_bridge",
            "__node:=rviz2",
        ]
        pids = self._pids_matching(needles)
        killed = self._kill_pids(pids, signal.SIGTERM)
        time.sleep(0.8)
        leftover = self._pids_matching(needles)
        killed += self._kill_pids(leftover, signal.SIGKILL)
        time.sleep(0.3)
        still = self._pids_matching(needles)
        return R8JobResult(
            ok=len(still) == 0,
            action="stop",
            command=cmd,
            returncode=0 if not still else 1,
            stdout=f"stopped pids={sorted(set(killed))} remaining={still}",
            stderr="",
            elapsed_s=time.time() - t0,
            detail={"swept": True, "killed": sorted(set(killed)), "remaining": still},
        )

    def _run_oneshot(self, action: str, **kwargs: Any) -> R8JobResult:
        self.write_request_file(kwargs)
        cmd = self.build_command(action, **kwargs)
        timeout = float(
            kwargs.get("timeout_s")
            or (120 if action == "compare" else 45 if action == "sync" else 90)
        )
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
                detail={"error": "TIMED_OUT", "request_path": kwargs.get("request_path")},
            )
        out = (proc.stdout or "")[-12000:]
        err = (proc.stderr or "")[-4000:]
        detail = self._extract_viz_payload(action, kwargs, out, proc.returncode == 0)
        detail["request_path"] = kwargs.get("request_path")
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
        detail: dict[str, Any] = {}
        if action == "plan":
            data = self._load_json_file(kwargs.get("out_path") or "")
            if data is None:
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
                "reason": (data or {}).get("reason"),
                "scene_source": (data or {}).get("scene_source"),
                "color": 0xC084FC,
                "layer": "moveit",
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
            if not moveit_path:
                side = self._load_json_file(str(Path(compare_out).with_suffix(".moveit.json")))
                moveit_path = self._path_from_obj(side)
            layers = []
            arm_from_last = False
            if report and isinstance(report.get("arm_planner"), dict):
                arm_from_last = (
                    str((report.get("arm_planner") or {}).get("source") or "")
                    == "plan/last"
                )
            if arm_path:
                layers.append(
                    {
                        "id": "r8_arm",
                        "label": "Arm Planner",
                        "path": arm_path,
                        "color": 0x3DD6C6,
                        "style": "dashed",
                        "source": "plan/last" if arm_from_last else "plan/run",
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
                        "layer": "moveit",
                    }
                )
            detail["viz"] = {
                "source": "r8_compare",
                "ok": bool(layers),
                "layers": layers,
                "arm_from_last": arm_from_last,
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
