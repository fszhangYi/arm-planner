from __future__ import annotations

import threading
import time
import uuid
from pathlib import Path
from typing import Any, Optional  # noqa: F401 — Any used by _fk_frame / workspace payloads

import numpy as np
import yaml

from arm_planner.planners import common as plan_common
from arm_planner.planners._result import make_result
from arm_planner.planners.registry import get_planner, list_algorithms, register_defaults
from arm_planner.robot.dh import DHRobot, load_robot_yaml
from arm_planner.scene.collision import CollisionChecker
from arm_planner.paths import profile_config_dir, write_last_profile_id
from arm_planner.scene.obstacles import load_scene_yaml, save_scene_yaml, scene_from_dict
from arm_planner.trajectory.generate import generate_timed_trajectory
from arm_planner.types import (
    CompareResult,
    JointState,
    PathMetrics,
    PlanParams,
    PlanResult,
    SceneState,
    TimedTrajectory,
    TrajectoryParams,
)


class ServiceError(Exception):
    def __init__(
        self,
        code: str,
        message: str,
        http_status: int = 400,
        *,
        detail: Optional[dict[str, Any]] = None,
    ) -> None:
        super().__init__(message)
        self.code = code
        self.message = message
        self.http_status = http_status
        self.detail = dict(detail or {})


class PlanningService:
    def __init__(self) -> None:
        register_defaults()
        self.robot: Optional[DHRobot] = None
        self.scene: SceneState = SceneState()
        self.defaults = PlanParams()
        self.traj_defaults = TrajectoryParams()
        self.last_result: Optional[PlanResult] = None
        self.last_plan_params: Optional[dict[str, Any]] = None
        self.last_contract_version: Optional[str] = None
        self.last_g7_template: Optional[dict[str, Any]] = None
        self.last_compare: Optional[CompareResult] = None
        self.last_trajectory: Optional[TimedTrajectory] = None
        self.last_trajectory_verify: Optional[dict[str, Any]] = None
        self.last_executability: Optional[dict[str, Any]] = None
        self.last_path_optimize: Optional[dict[str, Any]] = None
        self.last_traj_optimize: Optional[dict[str, Any]] = None
        self.last_optimize_compare: Optional[dict[str, Any]] = None
        self.current_profile_id: Optional[str] = None
        self.current_scene_id: Optional[str] = None
        self.last_scene_persist_path: Optional[str] = None
        self.r5_demo_start_q: Optional[list[float]] = None
        self.r5_demo_goal_q: Optional[list[float]] = None
        # Planning compute backend: python (default) | native (C++ extension)
        from arm_planner.native_bridge import resolve_backend

        self.planner_backend: str = resolve_backend()
        self._lock = threading.RLock()
        self.cancel_flag = threading.Event()
        self.planning = False
        self._native_session: Any = None
        self._case_dir: Optional[str] = None
        self.last_dynamics_params: Optional[dict[str, Any]] = None
        self._dynamics_recording: bool = False
        self._dynamics_buffer: list[dict[str, Any]] = []

    def _register_robot_assets(self, robot: DHRobot, *, case_dir: str | Path | None = None) -> None:
        """Register temp URDF/tool roots for ``/api/runtime/assets`` (no product hardcode)."""
        from arm_planner.runtime.assets import SESSION_ASSETS

        SESSION_ASSETS.clear()
        if case_dir:
            SESSION_ASSETS.register_root(case_dir)
            self._case_dir = str(Path(case_dir).resolve())
        else:
            self._case_dir = None
        urdf = getattr(robot, "urdf_path", None)
        if urdf:
            SESSION_ASSETS.register_root(urdf)
        pack = getattr(robot, "tool_mesh_pack", None)
        for g in getattr(pack, "geoms", []) or []:
            src = getattr(g, "source_path", None)
            if src:
                SESSION_ASSETS.register_file(src)
                if not getattr(g, "public_url", None):
                    g.public_url = SESSION_ASSETS.public_url(src)

    def set_current_profile(self, profile_id: str | None) -> None:
        with self._lock:
            self.current_profile_id = str(profile_id) if profile_id else None
            # Profile switch clears active scene until catalog bind / apply.
            self.current_scene_id = None
        if profile_id:
            try:
                write_last_profile_id(str(profile_id))
            except OSError:
                pass

    def set_current_scene_id(self, scene_id: str | None) -> None:
        with self._lock:
            self.current_scene_id = str(scene_id) if scene_id else None

    def profile_scene_override_path(self, profile_id: Optional[str] = None) -> Optional[Path]:
        pid = profile_id if profile_id is not None else self.current_profile_id
        if not pid:
            return None
        return profile_config_dir(str(pid)) / "scene.yaml"

    def persist_scene(self) -> Optional[str]:
        """Write current scene to the active profile's user override YAML."""
        with self._lock:
            scene = self.scene
            path = self.profile_scene_override_path()
        if path is None:
            # No profile yet — still keep a global override so edits are not lost.
            path = profile_config_dir("_default") / "scene.yaml"
        try:
            saved = save_scene_yaml(path, scene)
        except OSError as exc:
            raise ServiceError("persist_failed", f"场景无法写入磁盘: {exc}", 500) from exc
        with self._lock:
            self.last_scene_persist_path = str(saved)
        return str(saved)

    def load_robot(self, path: str | Path) -> dict[str, Any]:
        path = Path(path)
        robot = load_robot_yaml(path)
        case_dir = path.resolve().parent
        self._register_robot_assets(robot, case_dir=case_dir)
        demo_s: Optional[list[float]] = None
        demo_g: Optional[list[float]] = None
        try:
            with path.open("r", encoding="utf-8") as f:
                raw = yaml.safe_load(f) or {}
            if isinstance(raw.get("r5_demo_start_q"), list):
                demo_s = [float(x) for x in raw["r5_demo_start_q"]]
            if isinstance(raw.get("r5_demo_goal_q"), list):
                demo_g = [float(x) for x in raw["r5_demo_goal_q"]]
        except OSError:
            pass
        with self._lock:
            self.robot = robot
            self.r5_demo_start_q = demo_s
            self.r5_demo_goal_q = demo_g
        out = robot.summary().to_dict()
        if demo_s and demo_g:
            out["r5_demo_start_q"] = list(demo_s)
            out["r5_demo_goal_q"] = list(demo_g)
        return out

    def get_r5_demo_poses(self) -> dict[str, Any]:
        """R5 demo start/goal from loaded robot.yaml, else builtin profile meta."""
        with self._lock:
            s = list(self.r5_demo_start_q) if self.r5_demo_start_q else None
            g = list(self.r5_demo_goal_q) if self.r5_demo_goal_q else None
            pid = self.current_profile_id
        if not (s and g) and pid:
            from arm_planner.runtime.profiles import get_profile_meta

            meta = get_profile_meta(str(pid)) or {}
            if isinstance(meta.get("r5_demo_start_q"), list):
                s = [float(x) for x in meta["r5_demo_start_q"]]
            if isinstance(meta.get("r5_demo_goal_q"), list):
                g = [float(x) for x in meta["r5_demo_goal_q"]]
        ok = bool(s and g and len(s) > 0 and len(g) > 0)
        return {
            "ok": ok,
            "profile_id": pid,
            "start_q": s,
            "goal_q": g,
            "message": None if ok else "当前构型无 R5 演示起终点（请加载 elite_ec616）",
        }

    def load_scene(self, path: str | Path) -> dict[str, Any]:
        scene = load_scene_yaml(path)
        with self._lock:
            self.scene = scene
        return scene.to_dict()

    def load_scene_with_override(
        self, builtin_path: str | Path, profile_id: Optional[str] = None
    ) -> dict[str, Any]:
        """Load builtin scene, then replace with user override if present."""
        if profile_id:
            self.set_current_profile(profile_id)
        override = self.profile_scene_override_path(profile_id)
        if override is not None and override.exists():
            out = self.load_scene(override)
            out["source"] = "user_override"
            out["source_path"] = str(override)
            return out
        out = self.load_scene(builtin_path)
        out["source"] = "builtin"
        out["source_path"] = str(builtin_path)
        return out

    def reload_builtin_scene(self, *, persist: bool = True) -> dict[str, Any]:
        """Force-load the active profile's packaged scene (ignore user override).

        Prefer the active catalog scene when set; otherwise the profile default
        catalog scene; else the legacy single scene_*.yaml bundle.
        """
        with self._lock:
            pid = self.current_profile_id
            sid = self.current_scene_id
        if not pid:
            raise ServiceError("not_ready", "尚未选择构型，无法恢复内置场景", 400)
        try:
            return self.apply_catalog_scene(
                sid, persist=persist, profile_id=pid, allow_default=True
            )
        except ServiceError:
            pass
        from arm_planner.runtime.profiles import builtin_bundle_paths, user_bundle_paths

        try:
            robot_yaml, scene_yaml, _plan = builtin_bundle_paths(pid)
        except KeyError:
            try:
                robot_yaml, scene_yaml, _plan = user_bundle_paths(pid)
            except Exception as exc:
                raise ServiceError(
                    "unknown_profile", f"构型无打包场景: {pid}", 404
                ) from exc
        _ = robot_yaml
        out = self.load_scene(scene_yaml)
        out["source"] = "builtin_reload"
        out["source_path"] = str(scene_yaml)
        out["scene_id"] = sid
        if persist:
            out["persisted_to"] = self.persist_scene()
        return out

    def get_scenes_catalog(self, profile_id: Optional[str] = None) -> dict[str, Any]:
        """List named scenes + pose pairs for a profile (default: current)."""
        from arm_planner.runtime.scenes_catalog import load_catalog

        with self._lock:
            pid = profile_id or self.current_profile_id
            active = self.current_scene_id
        if not pid:
            raise ServiceError("not_ready", "尚未选择构型", 400)
        cat = load_catalog(str(pid))
        scenes_out = []
        for sc in cat.get("scenes") or []:
            scenes_out.append(
                {
                    "id": sc["id"],
                    "label": sc["label"],
                    "description": sc.get("description") or "",
                    "default_pose_pair": sc.get("default_pose_pair"),
                    "pose_pair_count": len(sc.get("pose_pairs") or []),
                    "pose_pairs": [
                        {
                            "id": pp["id"],
                            "label": pp["label"],
                            "description": pp.get("description") or "",
                            "seed": pp.get("seed"),
                            "start_q": list(pp.get("start_q") or []),
                            "goal_q": list(pp.get("goal_q") or []),
                            "path_optimize": pp.get("path_optimize"),
                            "raw_path": pp.get("raw_path"),
                        }
                        for pp in (sc.get("pose_pairs") or [])
                    ],
                }
            )
        active_id = active
        ids = {s["id"] for s in scenes_out}
        if active_id not in ids:
            active_id = cat.get("default_scene")
        return {
            "ok": True,
            "profile_id": pid,
            "catalog_path": cat.get("catalog_path"),
            "default_scene": cat.get("default_scene"),
            "active_scene_id": active_id,
            "scenes": scenes_out,
        }

    def apply_catalog_scene(
        self,
        scene_id: Optional[str] = None,
        *,
        persist: bool = True,
        profile_id: Optional[str] = None,
        allow_default: bool = False,
        apply_default_pose: bool = False,
    ) -> dict[str, Any]:
        """Switch to a named catalog scene under the (current) profile."""
        from arm_planner.runtime.scenes_catalog import (
            find_scene,
            load_catalog,
            resolve_scene_dict,
        )

        with self._lock:
            pid = profile_id or self.current_profile_id
        if not pid:
            raise ServiceError("not_ready", "尚未选择构型", 400)
        cat = load_catalog(str(pid))
        sid = (scene_id or "").strip() or None
        if not sid and allow_default:
            sid = cat.get("default_scene")
        if not sid:
            raise ServiceError("bad_request", "缺少 scene_id", 400)
        entry = find_scene(cat, sid)
        if entry is None:
            raise ServiceError("unknown_scene", f"未知场景: {sid}", 404)
        try:
            data = resolve_scene_dict(entry)
        except FileNotFoundError as exc:
            raise ServiceError("scene_missing", str(exc), 404) from exc
        except ValueError as exc:
            raise ServiceError("scene_invalid", str(exc), 400) from exc

        out = self.set_scene(data, persist=persist)
        with self._lock:
            self.current_scene_id = sid
        out["source"] = "catalog"
        out["scene_id"] = sid
        out["scene_label"] = entry.get("label")
        out["profile_id"] = pid
        out["pose_pairs"] = [
            {
                "id": pp["id"],
                "label": pp["label"],
                "description": pp.get("description") or "",
                "seed": pp.get("seed"),
                "start_q": list(pp.get("start_q") or []),
                "goal_q": list(pp.get("goal_q") or []),
                "path_optimize": pp.get("path_optimize"),
                "raw_path": pp.get("raw_path"),
            }
            for pp in (entry.get("pose_pairs") or [])
        ]
        out["default_pose_pair"] = entry.get("default_pose_pair")
        if apply_default_pose and entry.get("default_pose_pair"):
            try:
                pose = self.get_catalog_pose_pair(sid, entry["default_pose_pair"])
                out["applied_pose_pair"] = pose
            except ServiceError:
                pass
        return out

    def get_catalog_pose_pair(
        self,
        scene_id: Optional[str],
        pose_pair_id: str,
        *,
        profile_id: Optional[str] = None,
    ) -> dict[str, Any]:
        """Resolve a named start/goal pair under a scene (does not mutate scene)."""
        from arm_planner.runtime.scenes_catalog import (
            find_pose_pair,
            find_scene,
            load_catalog,
        )

        with self._lock:
            pid = profile_id or self.current_profile_id
            active = self.current_scene_id
        if not pid:
            raise ServiceError("not_ready", "尚未选择构型", 400)
        cat = load_catalog(str(pid))
        sid = (scene_id or active or cat.get("default_scene") or "").strip()
        entry = find_scene(cat, sid) if sid else None
        if entry is None:
            raise ServiceError("unknown_scene", f"未知场景: {sid or '(空)'}", 404)
        pp = find_pose_pair(entry, str(pose_pair_id).strip())
        if pp is None:
            raise ServiceError(
                "unknown_pose_pair",
                f"场景「{sid}」无起终点对: {pose_pair_id}",
                404,
            )
        start = list(pp.get("start_q") or [])
        goal = list(pp.get("goal_q") or [])
        if not start or not goal:
            raise ServiceError(
                "pose_incomplete",
                f"起终点对「{pose_pair_id}」缺少 start_q/goal_q",
                400,
            )
        out = {
            "ok": True,
            "profile_id": pid,
            "scene_id": sid,
            "scene_label": entry.get("label"),
            "pose_pair_id": pp["id"],
            "label": pp.get("label"),
            "description": pp.get("description") or "",
            "start_q": start,
            "goal_q": goal,
            "seed": pp.get("seed"),
        }
        if "path_optimize" in pp:
            out["path_optimize"] = bool(pp.get("path_optimize"))
        if "raw_path" in pp:
            out["raw_path"] = bool(pp.get("raw_path"))
        return out

    def set_scene(self, data: dict[str, Any], *, persist: bool = True) -> dict[str, Any]:
        scene = scene_from_dict(data)
        with self._lock:
            self.scene = scene
        out = scene.to_dict()
        if persist:
            out["persisted_to"] = self.persist_scene()
        return out

    def get_tool(self) -> dict[str, Any]:
        with self._lock:
            robot = self.robot
        if robot is None:
            raise ServiceError("model_not_loaded", "未加载机械臂模型", 400)
        tool = getattr(robot, "tool", None)
        if tool is None:
            return {"enabled": False, "type": "sphere", "pose": {"xyz": [0, 0, 0.08], "rpy": [0, 0, 0]}, "radius": 0.05}
        if hasattr(robot, "tool_dict"):
            return robot.tool_dict()
        return tool.to_dict()

    def set_tool(self, data: dict[str, Any]) -> dict[str, Any]:
        with self._lock:
            robot = self.robot
            if robot is None:
                raise ServiceError("model_not_loaded", "未加载机械臂模型", 400)
            if hasattr(robot, "set_tool"):
                robot.set_tool(data)
            else:
                raise ServiceError("unsupported", "当前模型不支持工具碰撞配置", 400)
            self._register_robot_assets(robot, case_dir=self._case_dir)
            if hasattr(robot, "tool_dict"):
                return robot.tool_dict()
            return robot.tool.to_dict()

    def profile_calibration_path(self, profile_id: Optional[str] = None) -> Optional[Path]:
        pid = profile_id if profile_id is not None else self.current_profile_id
        if not pid:
            return None
        return profile_config_dir(str(pid)) / "calibration.yaml"

    def get_calibration(self) -> dict[str, Any]:
        from arm_planner.robot.calibration import (
            audit_urdf_inertia,
            resolve_robot_urdf_path,
            tool_tcp_dict,
            viz_calibration_dict,
        )

        with self._lock:
            robot = self.robot
            pid = self.current_profile_id
            path = self.profile_calibration_path()
        if robot is None:
            raise ServiceError("model_not_loaded", "未加载机械臂模型", 400)
        urdf = resolve_robot_urdf_path(robot)
        stored = None
        if path is not None and path.exists():
            try:
                with path.open("r", encoding="utf-8") as f:
                    stored = yaml.safe_load(f) or {}
            except OSError:
                stored = None
        return {
            "profile_id": pid,
            "store_path": str(path) if path else None,
            "stored": stored,
            "viz": viz_calibration_dict(robot),
            "tool": tool_tcp_dict(robot),
            "inertia": audit_urdf_inertia(urdf),
        }

    def calibrate_fk_check(
        self,
        q: list[float],
        *,
        measured_xyz: Optional[list[float]] = None,
        measured_rpy: Optional[list[float]] = None,
        tcp: Optional[dict[str, Any]] = None,
        measured_flange: Any = None,
        measured_tcp: Any = None,
    ) -> dict[str, Any]:
        from arm_planner.robot.calibration import fk_flange_tcp_check

        with self._lock:
            robot = self.robot
        if robot is None:
            raise ServiceError("model_not_loaded", "未加载机械臂模型", 400)
        mf = measured_flange
        if mf is None and measured_xyz is not None:
            mf = {
                "xyz": list(measured_xyz),
                "rpy": list(measured_rpy) if measured_rpy is not None else None,
            }
        try:
            return fk_flange_tcp_check(
                robot,
                q,
                tcp=tcp,
                measured_flange=mf,
                measured_tcp=measured_tcp,
            )
        except ValueError as exc:
            raise ServiceError("validation_error", str(exc), 400) from exc

    def set_viz_calibration(
        self, data: dict[str, Any], *, persist: bool = True
    ) -> dict[str, Any]:
        from arm_planner.robot.calibration import apply_viz_calibration

        with self._lock:
            robot = self.robot
        if robot is None:
            raise ServiceError("model_not_loaded", "未加载机械臂模型", 400)
        try:
            viz = apply_viz_calibration(robot, data)
        except ValueError as exc:
            raise ServiceError("validation_error", str(exc), 400) from exc
        out: dict[str, Any] = {"viz": viz}
        if persist:
            out["persisted_to"] = self.persist_calibration()
        return out

    def persist_calibration(self) -> Optional[str]:
        """Write viz + tool TCP snapshot to profile calibration.yaml."""
        from arm_planner.robot.calibration import tool_tcp_dict, viz_calibration_dict

        with self._lock:
            robot = self.robot
            path = self.profile_calibration_path()
        if robot is None:
            raise ServiceError("model_not_loaded", "未加载机械臂模型", 400)
        if path is None:
            path = profile_config_dir("_default") / "calibration.yaml"
        payload = {
            "viz": viz_calibration_dict(robot),
            "tool": tool_tcp_dict(robot),
        }
        try:
            path.parent.mkdir(parents=True, exist_ok=True)
            with path.open("w", encoding="utf-8") as f:
                yaml.safe_dump(payload, f, allow_unicode=True, sort_keys=False)
        except OSError as exc:
            raise ServiceError("persist_failed", f"标定无法写入磁盘: {exc}", 500) from exc
        return str(path)

    def apply_stored_calibration(self) -> dict[str, Any]:
        """Apply profile calibration.yaml onto the loaded robot (if present)."""
        from arm_planner.robot.calibration import apply_viz_calibration

        path = self.profile_calibration_path()
        if path is None or not path.exists():
            return {"applied": False, "reason": "no_store"}
        try:
            with path.open("r", encoding="utf-8") as f:
                data = yaml.safe_load(f) or {}
        except OSError as exc:
            return {"applied": False, "reason": f"read_failed: {exc}"}
        with self._lock:
            robot = self.robot
        if robot is None:
            return {"applied": False, "reason": "no_robot"}
        applied: dict[str, Any] = {"applied": True, "path": str(path)}
        viz = data.get("viz") if isinstance(data.get("viz"), dict) else None
        if viz:
            apply_viz_calibration(robot, viz)
            applied["viz"] = True
        tool = data.get("tool") if isinstance(data.get("tool"), dict) else None
        if tool and hasattr(robot, "set_tool"):
            robot.set_tool(tool)
            applied["tool"] = True
        return applied

    def profile_dynamics_path(self, profile_id: Optional[str] = None) -> Optional[Path]:
        from arm_planner.dynamics.store import profile_dynamics_path

        pid = profile_id if profile_id is not None else self.current_profile_id
        if not pid:
            return profile_dynamics_path("_default")
        return profile_dynamics_path(str(pid))

    def dynamics_record_start(self) -> dict[str, Any]:
        with self._lock:
            self._dynamics_recording = True
            self._dynamics_buffer = []
        return {"ok": True, "recording": True, "n_buffered": 0}

    def dynamics_record_stop(self) -> dict[str, Any]:
        with self._lock:
            self._dynamics_recording = False
            n = len(self._dynamics_buffer)
            recording = False
        return {"ok": True, "recording": recording, "n_buffered": n}

    def dynamics_push_samples(self, samples: list[dict[str, Any]]) -> dict[str, Any]:
        if not isinstance(samples, list):
            raise ServiceError("validation_error", "samples 须为数组", 400)
        added = 0
        with self._lock:
            if not self._dynamics_recording:
                raise ServiceError("not_recording", "未处于 record 状态，请先 record/start", 400)
            for s in samples:
                if isinstance(s, dict):
                    self._dynamics_buffer.append(dict(s))
                    added += 1
            n = len(self._dynamics_buffer)
        return {"ok": True, "added": added, "n_buffered": n}

    def dynamics_recorded_samples(self) -> list[dict[str, Any]]:
        with self._lock:
            return list(self._dynamics_buffer)

    def dynamics_build_excitation(
        self,
        *,
        center_q: Optional[list[float]] = None,
        approach_from: Optional[list[float]] = None,
        intensity: Optional[str] = "strong",
        duration_s: float = 5.0,
        dt: float = 0.02,
        amplitude_rad: Optional[Any] = None,
        omega_rad_s: Optional[Any] = None,
        phase_rad: Optional[Any] = None,
        v_max: Any = None,
        a_max: Any = None,
        limit_margin_deg: float = 5.0,
        include_approach: bool = False,
        approach_duration_s: float = 1.5,
        include_return: bool = False,
        return_duration_s: float = 1.5,
        require_collision_ok: bool = True,
        store: bool = True,
    ) -> dict[str, Any]:
        """Build multi-sine ID excitation; publish as last_trajectory for export.

        Safety layers: joint-limit margin, v/a-capped ω; default no approach/return
        (center=current start, duration nudged so end≈start); collision verify;
        then export/pull R2 gates. ``intensity`` selects weak→max ladder.
        """
        from arm_planner.dynamics.excitation import build_multisine_excitation

        with self._lock:
            robot = self.robot
            pid = self.current_profile_id
        if robot is None:
            raise ServiceError("not_ready", "请先 load-profile", 400)

        try:
            summ = robot.summary()
            sd = summ.to_dict() if hasattr(summ, "to_dict") else {}
            nj = int(getattr(summ, "n_joints", None) or sd.get("n_joints") or 6)

            def _lim(name: str) -> list[float]:
                raw = getattr(robot, name, None)
                if raw is None:
                    raw = sd.get(name)
                if raw is None:
                    return []
                try:
                    return [float(x) for x in list(raw)[:nj]]
                except TypeError:
                    return []

            q_min = _lim("q_min")
            q_max = _lim("q_max")
        except Exception as exc:  # noqa: BLE001
            raise ServiceError("robot_error", f"读取关节限位失败: {exc}", 500) from exc
        if len(q_min) < nj or len(q_max) < nj:
            raise ServiceError("robot_error", "构型缺少 q_min/q_max", 500)

        center: list[float]
        if center_q is not None and len(center_q) >= nj:
            center = [float(x) for x in center_q[:nj]]
        else:
            start_q = None
            try:
                from arm_planner.runtime.profiles import get_profile_meta

                meta = get_profile_meta(str(pid)) if pid else None
                if isinstance(meta, dict) and isinstance(meta.get("start_q"), list):
                    start_q = meta.get("start_q")
            except Exception:  # noqa: BLE001
                start_q = None
            if isinstance(start_q, (list, tuple)) and len(start_q) >= nj:
                center = [float(x) for x in start_q[:nj]]
            else:
                center = [0.5 * (float(q_min[j]) + float(q_max[j])) for j in range(nj)]

        seed = approach_from
        if seed is None:
            seed = list(center)

        try:
            built = build_multisine_excitation(
                n_joints=nj,
                center_q=center,
                q_min=q_min[:nj],
                q_max=q_max[:nj],
                duration_s=duration_s,
                dt=dt,
                amplitude_rad=amplitude_rad,
                omega_rad_s=omega_rad_s,
                phase_rad=phase_rad,
                v_max=v_max,
                a_max=a_max,
                limit_margin_deg=limit_margin_deg,
                include_approach=include_approach,
                approach_from=seed,
                approach_duration_s=approach_duration_s,
                include_return=include_return,
                return_duration_s=return_duration_s,
                intensity=intensity,
                job_id="g11_excitation",
            )
        except ValueError as exc:
            raise ServiceError("validation_error", str(exc), 400) from exc

        traj = built["trajectory"]
        with self._lock:
            prev_traj = self.last_trajectory
            prev_verify = self.last_trajectory_verify
            self.last_trajectory = traj
            self.last_trajectory_verify = None

        verify = None
        try:
            verify = self.verify_trajectory_collision(
                source="timed",
                check_segments=True,
                stride=1,
                max_samples=0,
                store=True,
                attach_to_traj=True,
                triggered_by="g11_excitation",
            )
            traj.collision_verify = dict(verify)
            if require_collision_ok and not verify.get("ok"):
                with self._lock:
                    self.last_trajectory = prev_traj
                    self.last_trajectory_verify = prev_verify
                raise ServiceError(
                    "collision",
                    "激励轨迹碰撞复核失败；减小 amplitude 或更换 center_q",
                    409,
                )
        except ServiceError:
            raise
        except Exception as exc:  # noqa: BLE001
            if require_collision_ok:
                with self._lock:
                    self.last_trajectory = prev_traj
                    self.last_trajectory_verify = prev_verify
                raise ServiceError(
                    "collision",
                    f"激励轨迹碰撞复核异常: {exc}",
                    409,
                ) from exc
            built.setdefault("safety", {}).setdefault("warnings", []).append(
                f"collision verify skipped/error: {exc}"
            )

        if not store:
            with self._lock:
                self.last_trajectory = prev_traj
                self.last_trajectory_verify = prev_verify

        intensity_key = built.get("intensity") or "custom"
        intensity_preset = built.get("intensity_preset")
        label = (
            (intensity_preset or {}).get("label")
            if isinstance(intensity_preset, dict)
            else None
        )
        out = {
            "ok": True,
            "kind": built.get("kind"),
            "intensity": intensity_key,
            "intensity_preset": intensity_preset,
            "center_q": built.get("center_q"),
            "start_q": built.get("start_q"),
            "end_q": built.get("end_q"),
            "amplitude_rad": built.get("amplitude_rad"),
            "omega_rad_s": built.get("omega_rad_s"),
            "phase_rad": built.get("phase_rad"),
            "duration_s": built.get("duration_s"),
            "dt": built.get("dt"),
            "v_max": built.get("v_max"),
            "a_max": built.get("a_max"),
            "n_approach_samples": built.get("n_approach_samples"),
            "n_excite_samples": built.get("n_excite_samples"),
            "n_return_samples": built.get("n_return_samples"),
            "peak_abs_qd": built.get("peak_abs_qd"),
            "peak_abs_qdd": built.get("peak_abs_qdd"),
            "safety": built.get("safety"),
            "collision_verify": verify,
            "trajectory": traj.to_dict(include_samples=False),
            "stored": bool(store),
            "ui_blurb": (
                f"G11 激励 {label or intensity_key} · "
                f"{built.get('n_excite_samples')} 点 · "
                f"{float(built.get('duration_s') or 0):.1f}s · "
                f"margin {limit_margin_deg:g}°"
            ),
        }
        return out

    def dynamics_identify(
        self,
        *,
        samples: Optional[list[dict[str, Any]]] = None,
        method: str = "ols",
        tau_unit: str = "nm",
        include_gravity: bool = True,
        persist: bool = True,
        dry_run: bool = False,
    ) -> dict[str, Any]:
        from arm_planner.dynamics.identify import (
            format_ident_gate_failure,
            identify_from_samples,
            synthesize_samples,
        )

        meth = str(method or "ols").lower()
        if meth not in ("ols", "rls"):
            meth = "ols"
        truth = None
        if dry_run:
            truth, samples = synthesize_samples(include_gravity=include_gravity)
        elif samples is None:
            with self._lock:
                samples = list(self._dynamics_buffer)
        if not samples:
            raise ServiceError("no_samples", "无可用 samples（请先采数或传 dry_run）", 400)

        n_joints = None
        with self._lock:
            robot = self.robot
        if robot is not None:
            try:
                summ = robot.summary()
                n_joints = int(getattr(summ, "n_joints", None) or summ.to_dict().get("n_joints") or 6)
            except Exception:  # noqa: BLE001
                n_joints = 6

        ident = identify_from_samples(
            list(samples),
            method=meth,  # type: ignore[arg-type]
            n_joints=n_joints,
            tau_unit=tau_unit,
            include_gravity=include_gravity,
        )
        quality = ident.get("quality") or {}
        physics_ok = bool(quality.get("physics_ok", True))
        excitation_ok = bool(quality.get("excitation_ok", True))
        accept = bool(ident.get("ok")) and physics_ok and excitation_ok
        out: dict[str, Any] = {
            "ok": accept,
            "identification": ident,
            "quality": quality,
            "physics": ident.get("physics"),
            "excitation": ident.get("excitation"),
            "warnings": ident.get("warnings") or [],
            # Flatten common fields so Client/recipe can read without nesting.
            "params": ident.get("params"),
            "residual_rms": ident.get("residual_rms"),
            "method": meth,
            "n_samples": ident.get("n_samples"),
            "n_joints": ident.get("n_joints"),
        }
        if not accept:
            detail = format_ident_gate_failure(
                ident,
                gate="FAIL",
                require_physics=True,
                require_excitation=True,
            )
            out["error"] = detail.get("error") or "physics_or_excitation_gate"
            out["message"] = detail.get("message") or "质量门禁未通过"
            out["gate_reasons"] = detail.get("reasons") or []
            out["gate_joint_details"] = detail.get("joint_details") or []
            out["gate_hints"] = detail.get("hints") or []
            out["failure_detail"] = detail
        if truth is not None:
            out["synthetic_truth"] = truth
        if accept and persist:
            payload = {
                "params": ident.get("params"),
                "method": meth,
                "tau_unit": tau_unit,
                "n_samples": ident.get("n_samples"),
                "residual_rms": ident.get("residual_rms"),
                "dry_run": dry_run,
            }
            out["stored"] = self.set_dynamics_params(payload, persist=True)
        elif ident.get("ok"):
            with self._lock:
                self.last_dynamics_params = {
                    "params": ident.get("params"),
                    "method": meth,
                    "tau_unit": tau_unit,
                    "n_samples": ident.get("n_samples"),
                    "residual_rms": ident.get("residual_rms"),
                }
        return out

    def get_dynamics_params(self) -> dict[str, Any]:
        from arm_planner.dynamics.store import load_dynamics

        with self._lock:
            pid = self.current_profile_id
            mem = self.last_dynamics_params
            path = self.profile_dynamics_path()
        stored = load_dynamics(path) if path is not None else None
        return {
            "ok": True,
            "profile_id": pid,
            "store_path": str(path) if path else None,
            "stored": stored,
            "last": mem,
            "recording": self._dynamics_recording,
            "n_buffered": len(self._dynamics_buffer),
        }

    def set_dynamics_params(
        self, data: dict[str, Any], *, persist: bool = True
    ) -> dict[str, Any]:
        from arm_planner.dynamics.store import save_dynamics

        if not isinstance(data, dict) or data.get("params") is None:
            raise ServiceError("validation_error", "data 须含 params", 400)
        with self._lock:
            self.last_dynamics_params = dict(data)
            path = self.profile_dynamics_path()
            pid = self.current_profile_id
        out: dict[str, Any] = {
            "ok": True,
            "profile_id": pid,
            "params": data.get("params"),
        }
        if persist and path is not None:
            try:
                out["persisted_to"] = save_dynamics(path, dict(data))
            except OSError as exc:
                raise ServiceError("persist_failed", f"dynamics 无法写入: {exc}", 500) from exc
        return out

    def load_plan_defaults(self, path: str | Path) -> dict[str, Any]:
        with Path(path).open("r", encoding="utf-8") as f:
            data = yaml.safe_load(f) or {}
        algo = data.pop("default_algorithm", None)
        params = PlanParams(**{k: v for k, v in data.items() if k in PlanParams.__dataclass_fields__})
        if algo:
            params.algorithm = str(algo)
        with self._lock:
            self.defaults = params
        return params.to_dict()

    def load_case_dir(self, case_dir: str | Path) -> dict[str, Any]:
        case_dir = Path(case_dir)
        out: dict[str, Any] = {}

        def _pick(*names: str) -> Optional[Path]:
            for name in names:
                p = case_dir / name
                if p.exists():
                    return p
            # glob fallbacks (examples/cs66 style)
            for pattern in names:
                if "*" in pattern or "?" in pattern:
                    hits = sorted(case_dir.glob(pattern))
                    if hits:
                        return hits[0]
            return None

        robot_path = _pick("robot.yaml", "robot_*.yaml")
        scene_path = _pick("scene.yaml", "scene_*.yaml")
        plan_path = _pick("plan_defaults.yaml", "*plan*defaults*.yaml")
        if robot_path is not None:
            out["robot"] = self.load_robot(robot_path)
            out["robot_path"] = str(robot_path)
        if scene_path is not None:
            out["scene"] = self.load_scene(scene_path)
            out["scene_path"] = str(scene_path)
        if plan_path is not None:
            out["defaults"] = self.load_plan_defaults(plan_path)
            out["defaults_path"] = str(plan_path)
        return out

    def load_examples_bundle(
        self,
        robot_yaml: str | Path,
        scene_yaml: str | Path,
        plan_yaml: str | Path,
        *,
        profile_id: Optional[str] = None,
    ) -> dict[str, Any]:
        if profile_id:
            self.set_current_profile(profile_id)
        out = {
            "robot": self.load_robot(robot_yaml),
            "scene": self.load_scene_with_override(scene_yaml, profile_id=profile_id),
            "defaults": self.load_plan_defaults(plan_yaml),
        }
        cal = self.apply_stored_calibration()
        if cal.get("applied"):
            out["calibration"] = cal
        return out

    def algorithms(self) -> list[str]:
        return list_algorithms()

    def request_cancel(self) -> None:
        self.cancel_flag.set()
        sess = getattr(self, "_native_session", None)
        if sess is not None:
            try:
                sess.request_cancel()
            except Exception:
                pass

    def get_planner_backend(self) -> dict[str, Any]:
        from arm_planner.native_bridge import native_available, native_import_error

        return {
            "backend": self.planner_backend,
            "native_available": native_available(),
            "native_error": native_import_error(),
            "options": ["python", "native"],
            "notes": (
                "native=C++ DLL/pyd（L0 胶囊碰撞 + Bi-RRT，释放 GIL）；"
                "mesh/自碰仅 python 路径完整支持，native 在非 sphere_approx 时回退 python。"
            ),
        }

    def set_planner_backend(self, backend: str) -> dict[str, Any]:
        from arm_planner.native_bridge import native_available, resolve_backend

        raw = str(backend or "python").strip().lower()
        if raw in {"native", "dll", "cpp", "c++"}:
            if not native_available():
                raise ServiceError(
                    "native_unavailable",
                    "native 扩展未编译或导入失败，请先运行 scripts/build_native.ps1",
                    400,
                )
            self.planner_backend = "native"
        else:
            self.planner_backend = resolve_backend("python")
        return self.get_planner_backend()

    def _plan_path_once(
        self,
        *,
        robot: DHRobot,
        scene: SceneState,
        start_a: np.ndarray,
        goal_a: np.ndarray,
        params: PlanParams,
        seed: int,
        allow_direct: bool,
        use_native: bool,
        backend_note: Optional[str],
        planner: Any,
    ) -> PlanResult:
        """One geometry plan (+ R5). Does not publish last_* or generate trajectory."""
        from arm_planner.native_bridge import NativePlannerSession

        t0 = time.perf_counter()
        if use_native:
            sess = NativePlannerSession(robot, scene)
            with self._lock:
                self._native_session = sess
            try:
                raw = sess.plan_bi_rrt(
                    start_a,
                    goal_a,
                    {
                        "seed": int(seed),
                        "max_iterations": int(params.max_iterations),
                        "goal_tolerance": float(params.goal_tolerance),
                        "step_size": float(params.step_size),
                        "collision_resolution": float(params.collision_resolution),
                        "timeout_s": float(params.timeout_s or 0),
                        "goal_bias": float(params.extra.get("goal_bias", 0.25)),
                    },
                )
            finally:
                with self._lock:
                    self._native_session = None
            path_arr = [np.asarray(p, dtype=float) for p in (raw.get("path") or [])]
            result = make_result(
                algorithm=params.algorithm,
                params=params,
                robot=robot,
                start=start_a,
                goal=goal_a,
                seed=int(seed),
                t0=t0,
                success=bool(raw.get("success")),
                message=str(raw.get("message") or ""),
                path=path_arr,
                n_nodes=int(raw.get("n_nodes") or 0),
                n_iterations=int(raw.get("n_iterations") or 0),
                warnings=[
                    "planner_backend=native (C++ L0 + Bi-RRT, GIL released)",
                    f"native_time_ms={float(raw.get('time_ms') or 0):.1f}",
                    f"plan_seed={int(seed)}",
                ],
            )
            if raw.get("time_ms") is not None:
                result.metrics.time_ms = float(raw["time_ms"])
            if result.success and result.path and len(result.path) >= 2:
                checker_n = CollisionChecker(robot, scene)
                result = self._apply_path_geometry(result, checker_n, params)
                result = self._apply_traj_optimize(result, checker_n, params, robot=robot)
            return result

        checker = CollisionChecker(robot, scene)
        start_bad = checker.invalid_reason(start_a)
        goal_bad = checker.invalid_reason(goal_a)
        if start_bad or goal_bad:
            msg_parts = []
            if start_bad:
                msg_parts.append(f"起点无效（{start_bad}）")
            if goal_bad:
                msg_parts.append(f"终点无效（{goal_bad}）")
            result = make_result(
                algorithm=params.algorithm,
                params=params,
                robot=robot,
                start=start_a,
                goal=goal_a,
                seed=int(seed),
                t0=t0,
                success=False,
                message="；".join(msg_parts),
                path=[],
                n_nodes=0,
                n_iterations=0,
            )
        elif allow_direct and checker.is_segment_valid(
            start_a, goal_a, float(params.collision_resolution)
        ):
            result = make_result(
                algorithm=params.algorithm,
                params=params,
                robot=robot,
                start=start_a,
                goal=goal_a,
                seed=int(seed),
                t0=t0,
                success=True,
                message="直连可行（跳过随机树）",
                path=[start_a, goal_a],
                n_nodes=2,
                n_iterations=0,
                warnings=["start→goal 直线段无碰撞，已直接采用", f"plan_seed={int(seed)}"],
            )
        else:
            # Override seed for this attempt without mutating caller's params object long-term.
            attempt_params = params.merged({"seed": int(seed)})
            result = planner.plan(  # type: ignore[attr-defined]
                start_a,
                goal_a,
                robot,
                checker,
                attempt_params,
                cancel=self.cancel_flag.is_set,
            )
            result.warnings = list(result.warnings or []) + [f"plan_seed={int(seed)}"]
            if result.success and result.path and len(result.path) >= 2:
                result = self._apply_path_geometry(result, checker, attempt_params)
                result = self._apply_traj_optimize(
                    result, checker, attempt_params, robot=robot
                )
        result.warnings = list(result.warnings or []) + ["planner_backend=python"]
        if backend_note:
            result.warnings.append(backend_note)
        return result

    def _snapshot_plan_params(
        self,
        *,
        start: list[float] | np.ndarray,
        goal: list[float] | np.ndarray,
        params: PlanParams,
        seed_used: int,
    ) -> dict[str, Any]:
        """Freeze request knobs for G6 diagnose / reseed retry."""
        extra = params.extra if isinstance(params.extra, dict) else {}
        return {
            "algorithm": str(params.algorithm),
            "seed": int(params.seed) if params.seed is not None else None,
            "seed_used": int(seed_used),
            "start": [float(x) for x in np.asarray(start, dtype=float).reshape(-1)],
            "goal": [float(x) for x in np.asarray(goal, dtype=float).reshape(-1)],
            "timeout_s": float(params.timeout_s) if params.timeout_s is not None else None,
            "max_iterations": int(params.max_iterations)
            if params.max_iterations is not None
            else None,
            "space": str(params.space),
            "path_optimize": bool(extra.get("path_optimize", False)),
            "traj_optimize": bool(extra.get("traj_optimize", False)),
            "extra": {
                k: extra[k]
                for k in (
                    "path_optimize",
                    "traj_optimize",
                    "backend",
                    "planner_backend",
                    "collision_replan_attempts",
                    "collision_replan_seed_stride",
                )
                if k in extra
            },
            "profile_id": self.current_profile_id,
            "scene_id": self.current_scene_id,
        }

    def _store_last_plan(
        self,
        result: PlanResult,
        *,
        start: list[float] | np.ndarray,
        goal: list[float] | np.ndarray,
        params: PlanParams,
        clear_trajectory: bool = False,
        trajectory: Optional[TimedTrajectory] = None,
        trajectory_verify: Optional[dict[str, Any]] = None,
    ) -> None:
        snap = self._snapshot_plan_params(
            start=start,
            goal=goal,
            params=params,
            seed_used=int(getattr(result, "seed_used", params.seed or 0) or 0),
        )
        with self._lock:
            self.last_result = result
            self.last_plan_params = snap
            self.last_executability = None
            if clear_trajectory:
                self.last_trajectory = None
                self.last_trajectory_verify = (
                    dict(trajectory_verify)
                    if isinstance(trajectory_verify, dict)
                    else None
                )
            else:
                if trajectory is not None:
                    self.last_trajectory = trajectory
                if trajectory_verify is not None:
                    self.last_trajectory_verify = dict(trajectory_verify)

    def _publish_plan_failure(
        self,
        *,
        robot: DHRobot,
        start_a: np.ndarray,
        goal_a: np.ndarray,
        params: PlanParams,
        seed: int,
        message: str,
        warnings: Optional[list[str]] = None,
        store: bool = True,
    ) -> PlanResult:
        result = make_result(
            algorithm=params.algorithm,
            params=params,
            robot=robot,
            start=start_a,
            goal=goal_a,
            seed=int(seed),
            t0=time.perf_counter(),
            success=False,
            message=message,
            path=[],
            n_nodes=0,
            n_iterations=0,
            warnings=list(warnings or []),
        )
        if store:
            self._store_last_plan(
                result,
                start=start_a,
                goal=goal_a,
                params=params,
                clear_trajectory=True,
            )
        return result

    def run_plan(
        self,
        start: list[float],
        goal: list[float],
        params_override: Optional[dict[str, Any]] = None,
        *,
        store: bool = True,
    ) -> PlanResult:
        with self._lock:
            if self.planning:
                raise ServiceError("plan_in_progress", "已有规划任务在执行", 409)
            if self.robot is None:
                raise ServiceError("model_not_loaded", "未加载机械臂模型", 400)
            robot = self.robot
            scene = self.scene
            params = self.defaults.merged(params_override)
            self.planning = True
            self.cancel_flag.clear()

        try:
            if params.space != "joint":
                raise ServiceError("validation_error", "P0 仅支持 joint 空间", 400)
            try:
                planner = get_planner(params.algorithm)
            except KeyError as e:
                raise ServiceError("unknown_algorithm", str(e), 400) from e

            start_a = np.asarray(start, dtype=float).reshape(-1)
            goal_a = np.asarray(goal, dtype=float).reshape(-1)
            if start_a.size != robot.dof or goal_a.size != robot.dof:
                raise ServiceError(
                    "validation_error",
                    f"start/goal 维度必须为 {robot.dof}",
                    400,
                )

            from arm_planner.native_bridge import resolve_backend

            req_backend = None
            if isinstance(params.extra, dict):
                req_backend = params.extra.get("backend") or params.extra.get(
                    "planner_backend"
                )
            backend = resolve_backend(req_backend or self.planner_backend)
            use_native = (
                backend == "native"
                and str(params.algorithm) == "bi_rrt"
                and str(getattr(scene, "collision_mode", "sphere_approx"))
                == "sphere_approx"
            )
            if backend == "native" and not use_native:
                backend_note = (
                    f"requested native but using python "
                    f"(algo={params.algorithm}, collision_mode={scene.collision_mode})"
                )
            else:
                backend_note = None

            base_seed = int(params.seed if params.seed is not None else 0)
            extra = params.extra if isinstance(params.extra, dict) else {}
            max_attempts = int(extra.get("collision_replan_attempts", 5) or 5)
            max_attempts = max(1, min(20, max_attempts))
            seed_stride = int(extra.get("collision_replan_seed_stride", 10007) or 10007)

            attempt_notes: list[str] = []
            hard_fail: Optional[PlanResult] = None
            # Keep last geometric path for viz when only timed-traj collides.
            last_geom: Optional[PlanResult] = None
            last_traj_hit: Optional[dict[str, Any]] = None

            for attempt in range(max_attempts):
                if self.cancel_flag.is_set():
                    return self._publish_plan_failure(
                        robot=robot,
                        start_a=start_a,
                        goal_a=goal_a,
                        params=params,
                        seed=base_seed + attempt * seed_stride,
                        message="规划已取消",
                        warnings=attempt_notes + ["cancelled"],
                        store=store,
                    )
                seed = int(base_seed + attempt * seed_stride)
                # Direct start→goal is deterministic: only try on first attempt.
                allow_direct = attempt == 0
                result = self._plan_path_once(
                    robot=robot,
                    scene=scene,
                    start_a=start_a,
                    goal_a=goal_a,
                    params=params,
                    seed=seed,
                    allow_direct=allow_direct,
                    use_native=use_native,
                    backend_note=backend_note,
                    planner=planner,
                )
                # Invalid start/goal cannot be fixed by reseeding.
                if (not result.success) and result.path == [] and result.metrics.message and (
                    "起点无效" in (result.metrics.message or "")
                    or "终点无效" in (result.metrics.message or "")
                ):
                    hard_fail = result
                    break
                if not result.success or not result.path or len(result.path) < 2:
                    attempt_notes.append(
                        f"attempt {attempt + 1}/{max_attempts} seed={seed}: 未找到路径"
                    )
                    continue

                last_geom = result
                try:
                    traj = self.generate_trajectory(
                        result=result,
                        auto_verify=True,
                        store=False,
                        require_collision_ok=True,
                    )
                except ServiceError as exc:
                    if exc.code == "trajectory_collision":
                        n_hit = int((exc.detail or {}).get("collision_count") or 0)
                        if isinstance(exc.detail, dict):
                            last_traj_hit = dict(exc.detail)
                        attempt_notes.append(
                            f"attempt {attempt + 1}/{max_attempts} seed={seed}: "
                            f"轨迹碰撞 {n_hit} 处 → 丢弃轨迹并重规划（保留几何路径供查看）"
                        )
                        continue
                    attempt_notes.append(
                        f"attempt {attempt + 1}/{max_attempts} seed={seed}: "
                        f"轨迹生成失败 {exc.message}"
                    )
                    continue
                except Exception as exc:  # noqa: BLE001
                    attempt_notes.append(
                        f"attempt {attempt + 1}/{max_attempts} seed={seed}: "
                        f"轨迹生成异常 {exc}"
                    )
                    continue

                # Accept only collision-free timed trajectory.
                result.warnings = list(result.warnings or []) + [
                    f"轨迹已生成 duration={traj.duration:.3f}s samples={traj.n_samples}",
                    "轨迹碰撞复核通过"
                    f"（timed 点 {(traj.collision_verify or {}).get('points_checked')} "
                    f"+ 段 {(traj.collision_verify or {}).get('segments_checked')}）",
                ]
                if attempt > 0:
                    result.warnings.append(
                        f"前 {attempt} 次因碰撞丢弃后，第 {attempt + 1} 次重规划成功"
                    )
                if attempt_notes:
                    result.warnings.extend(attempt_notes)
                if store:
                    self._store_last_plan(
                        result,
                        start=start_a,
                        goal=goal_a,
                        params=params,
                        trajectory=traj,
                        trajectory_verify=dict(traj.collision_verify or {}),
                    )
                    try:
                        exec_rep = self.check_trajectory_executability(
                            include_tt=False,
                            store=True,
                            triggered_by="auto",
                        )
                        if exec_rep.get("ok"):
                            result.warnings.append(
                                "可执行性 L1 通过：peak|qd|="
                                f"{(exec_rep.get('peaks') or {}).get('qd_max_rad_s')} rad/s"
                            )
                        else:
                            codes = sorted(
                                {
                                    str(f.get("code"))
                                    for f in (exec_rep.get("faults") or [])
                                    if f.get("code")
                                }
                            )
                            result.warnings.append(
                                f"可执行性 L1 未通过：{','.join(codes) or 'faults'}"
                            )
                    except Exception as exc:  # noqa: BLE001
                        result.warnings.append(f"可执行性 L1 检查失败: {exc}")
                return result

            if hard_fail is not None:
                if store:
                    self._store_last_plan(
                        hard_fail,
                        start=start_a,
                        goal=goal_a,
                        params=params,
                        clear_trajectory=True,
                    )
                return hard_fail

            # Geometric path found, but every timed trajectory still collided:
            # keep path for 3D inspection; do not publish timed traj / success.
            if last_geom is not None and last_geom.path:
                n_hit = int((last_traj_hit or {}).get("collision_count") or 0)
                msg = (
                    f"几何路径已找到，但 {max_attempts} 次赋时轨迹均碰撞"
                    f"（最近 {n_hit} 处）· 已保留路径供查看，未发布可执行轨迹"
                    f"（seed={base_seed}… stride={seed_stride}）"
                )
                last_geom.success = False
                if last_geom.metrics is not None:
                    last_geom.metrics.success = False
                    last_geom.metrics.message = msg
                last_geom.warnings = list(last_geom.warnings or []) + list(attempt_notes)
                if store:
                    self._store_last_plan(
                        last_geom,
                        start=start_a,
                        goal=goal_a,
                        params=params,
                        clear_trajectory=True,
                        trajectory_verify=(
                            dict(last_traj_hit) if last_traj_hit else None
                        ),
                    )
                return last_geom

            msg = (
                f"规划失败：{max_attempts} 次尝试后仍无可行路径/轨迹"
                f"（seed={base_seed}… stride={seed_stride}）"
            )
            return self._publish_plan_failure(
                robot=robot,
                start_a=start_a,
                goal_a=goal_a,
                params=params,
                seed=base_seed,
                message=msg,
                warnings=attempt_notes,
                store=store,
            )
        finally:
            with self._lock:
                self.planning = False

    def run_compare(
        self,
        algorithms: list[str],
        start: list[float],
        goal: list[float],
        params_override: Optional[dict[str, Any]] = None,
    ) -> CompareResult:
        runs: list[PlanResult] = []
        base = dict(params_override or {})
        seed0 = base.get("seed", self.defaults.seed)
        for i, algo in enumerate(algorithms):
            override = dict(base)
            override["algorithm"] = algo
            if seed0 is not None:
                override["seed"] = int(seed0) + i
            runs.append(self.run_plan(start, goal, override))
        ranking = sorted(
            [
                {
                    "algorithm": r.algorithm,
                    "job_id": r.job_id,
                    "path_length": r.metrics.path_length,
                    "time_ms": r.metrics.time_ms,
                    "n_waypoints": r.metrics.n_waypoints,
                    "success": r.success,
                }
                for r in runs
            ],
            key=lambda x: (not x["success"], x["path_length"], x["time_ms"]),
        )
        result = CompareResult(compare_id=str(uuid.uuid4()), runs=runs, ranking=ranking)
        with self._lock:
            self.last_compare = result
            # Activate the best-ranked successful run (else first run).
            best = next((r for r in runs if r.algorithm == ranking[0]["algorithm"]), runs[0])
            self.last_result = best
            self.last_trajectory = None
            self.last_trajectory_verify = None
            self.last_executability = None
        if best.success and best.path and len(best.path) >= 2:
            try:
                self.generate_trajectory(result=best, auto_verify=True)
            except Exception:
                pass
        return result

    def select_compare_run(
        self,
        *,
        algorithm: Optional[str] = None,
        job_id: Optional[str] = None,
        index: Optional[int] = None,
    ) -> PlanResult:
        """Activate one run from the last compare as current plan + regenerate trajectory."""
        with self._lock:
            cmp = self.last_compare
        if cmp is None or not cmp.runs:
            raise ServiceError("not_found", "尚无对比结果可切换", 404)

        chosen: Optional[PlanResult] = None
        if job_id:
            chosen = next((r for r in cmp.runs if r.job_id == job_id), None)
        elif algorithm:
            matches = [r for r in cmp.runs if r.algorithm == algorithm]
            chosen = matches[-1] if matches else None
        elif index is not None:
            if index < 0 or index >= len(cmp.runs):
                raise ServiceError("validation_error", f"index 越界: {index}", 400)
            chosen = cmp.runs[index]
        else:
            raise ServiceError("validation_error", "请提供 algorithm / job_id / index 之一", 400)

        if chosen is None:
            raise ServiceError("not_found", "对比结果中未找到该算法/任务", 404)

        with self._lock:
            self.last_result = chosen
            self.last_trajectory = None
            self.last_trajectory_verify = None
            self.last_executability = None
        if chosen.success and chosen.path and len(chosen.path) >= 2:
            try:
                self.generate_trajectory(
                    result=chosen,
                    auto_verify=True,
                    store=True,
                    require_collision_ok=True,
                )
            except ServiceError as exc:
                if exc.code == "trajectory_collision":
                    n_hit = int((exc.detail or {}).get("collision_count") or 0)
                    chosen.success = False
                    chosen.path = []
                    chosen.metrics.success = False
                    chosen.metrics.n_waypoints = 0
                    chosen.metrics.path_length = 0.0
                    chosen.metrics.message = (
                        f"对比选中结果轨迹碰撞（{n_hit} 处），已丢弃路径"
                    )
                    chosen.warnings = list(chosen.warnings or []) + [exc.message]
                    with self._lock:
                        self.last_result = chosen
                        self.last_trajectory = None
                else:
                    chosen.warnings = list(chosen.warnings or []) + [
                        f"轨迹生成失败: {exc.message}"
                    ]
            except Exception as exc:  # noqa: BLE001
                chosen.warnings = list(chosen.warnings or []) + [f"轨迹生成失败: {exc}"]
        return chosen

    def health(self) -> dict[str, Any]:
        import json as _json

        from arm_planner.paths import config_dir

        bind_host = "127.0.0.1"
        port = 7050
        try:
            host_path = config_dir() / "host.json"
            if host_path.is_file():
                data = _json.loads(host_path.read_text(encoding="utf-8"))
                bind_host = str(data.get("bind_host") or bind_host)
                port = int(data.get("port") or port)
        except Exception:  # noqa: BLE001
            pass
        name = getattr(self.robot, "name", None) if self.robot else None
        return {
            "ok": True,
            "app": "arm-planner",
            "version": "0.1.0",
            "planning": self.planning,
            "model_loaded": self.robot is not None,
            "robot_name": name,
            "bind_host": bind_host,
            "port": port,
            "listen": f"{bind_host}:{port}",
        }

    def _scene_obstacles(self) -> list[dict[str, Any]]:
        obstacles = []
        for obs in self.scene.obstacles:
            obstacles.append(
                {
                    "id": obs.id,
                    "type": obs.type,
                    "xyz": list(obs.pose.xyz),
                    "rpy": list(obs.pose.rpy),
                    "radius": obs.radius,
                    "size": list(obs.size) if obs.size else None,
                    "enabled": bool(obs.enabled),
                }
            )
        return obstacles

    def _viz_meta(self) -> dict[str, Any]:
        from arm_planner.paths_models import models_public_url
        from arm_planner.runtime.assets import SESSION_ASSETS

        name = getattr(self.robot, "name", "") if self.robot else ""
        urdf = None
        joint_names: list[str] = []
        joint_offset_rad: list[float] = []
        joint_signs: list[float] = []
        mirror_y = False
        if self.robot is not None:
            joint_names = list(
                getattr(self.robot, "viz_joint_names", None)
                or getattr(self.robot, "joint_names", [])
                or []
            )
            offs = getattr(self.robot, "viz_joint_offset_rad", None)
            signs = getattr(self.robot, "viz_joint_signs", None)
            joint_offset_rad = [float(x) for x in offs] if offs else [0.0] * len(joint_names)
            joint_signs = [float(x) for x in signs] if signs else [1.0] * len(joint_names)
            mirror_y = bool(getattr(self.robot, "viz_mirror_y", False))
            # Explicit viz.urdf: public URL, or absolute → builtin CS66 /models, else session assets
            viz_urdf = getattr(self.robot, "viz_urdf", None)
            if viz_urdf:
                s = str(viz_urdf)
                if s.startswith("/"):
                    urdf = s
                else:
                    urdf = models_public_url(s) or SESSION_ASSETS.public_url(s)
            if urdf is None:
                urdf_path = getattr(self.robot, "urdf_path", None)
                urdf = models_public_url(urdf_path) or SESSION_ASSETS.public_url(urdf_path)
            # Builtin CS66 / EC616 fixed URLs
            if urdf is None:
                from arm_planner.paths_models import (
                    models_mount_dir,
                    resolve_ec616_models_dir,
                )

                key = str(name).lower()
                mount = models_mount_dir()
                if "ec616" in key or name == "elite_ec616":
                    if resolve_ec616_models_dir() is not None or (
                        mount and (mount / "ec616" / "ec616.urdf").is_file()
                    ):
                        urdf = "/models/ec616/ec616.urdf"
                elif "cs66" in key or name == "elite_cs66":
                    from arm_planner.paths_models import resolve_cs66_models_dir

                    if resolve_cs66_models_dir() is not None or (
                        mount and (mount / "cs66" / "cs66.urdf").is_file()
                    ):
                        urdf = "/models/cs66/cs66.urdf"
        return {
            "robot_name": name,
            "urdf": urdf,
            "joint_names": joint_names,
            "joint_offset_rad": joint_offset_rad,
            "joint_signs": joint_signs,
            "mirror_y": mirror_y,
        }

    def fk_pose(self, q: list[float]) -> dict[str, Any]:
        from arm_planner.robot.pose_math import pose_from_T

        with self._lock:
            robot = self.robot
        if robot is None:
            raise ServiceError("model_not_loaded", "未加载机械臂模型", 400)
        q_a = np.asarray(q, dtype=float).reshape(-1)
        if q_a.size != robot.dof:
            raise ServiceError("validation_error", f"q 维度必须为 {robot.dof}", 400)
        T = robot.endeffector(q_a)
        pose = pose_from_T(T)
        return {"q": q_a.tolist(), "pose": pose, "ee": pose["xyz"]}

    def ik_pose(
        self,
        xyz: list[float],
        rpy: list[float],
        seed_q: Optional[list[float]] = None,
    ) -> dict[str, Any]:
        from arm_planner.robot.pose_math import T_from_pose, ik_numeric, pose_from_T

        with self._lock:
            robot = self.robot
        if robot is None:
            raise ServiceError("model_not_loaded", "未加载机械臂模型", 400)
        if seed_q is None:
            seed = 0.5 * (robot.q_min + robot.q_max)
        else:
            seed = np.asarray(seed_q, dtype=float).reshape(-1)
            if seed.size != robot.dof:
                raise ServiceError("validation_error", f"seed_q 维度必须为 {robot.dof}", 400)
        from arm_planner.robot.pose_math import rot_log

        target = T_from_pose(xyz, rpy)
        q_sol, ok, residual = ik_numeric(robot, target, seed)
        # Failed IK must not silently replace a valid seed with a bad approx
        # (GUI joint-space plan used to overwrite teach/demo q every run).
        if ok or seed_q is None:
            q_out = q_sol
            kept_seed = False
        else:
            q_out = seed
            kept_seed = True
        T = robot.endeffector(q_out)
        dp = target[:3, 3] - T[:3, 3]
        dw = rot_log(target[:3, :3] @ T[:3, :3].T)
        out: dict[str, Any] = {
            "ok": bool(ok),
            "q": q_out.tolist(),
            "residual": float(residual),
            "pos_err_m": float(np.linalg.norm(dp)),
            "rot_err_rad": float(np.linalg.norm(dw)),
            "pose": pose_from_T(T),
            "kept_seed": bool(kept_seed),
        }
        if kept_seed:
            out["approx_q"] = q_sol.tolist()
        return out

    def preview_fk(self, q: list[float]) -> dict[str, Any]:
        from arm_planner.robot.pose_math import pose_from_T

        with self._lock:
            robot = self.robot
        if robot is None:
            raise ServiceError("model_not_loaded", "未加载机械臂模型", 400)
        q_a = np.asarray(q, dtype=float).reshape(-1)
        if q_a.size != robot.dof:
            raise ServiceError("validation_error", f"q 维度必须为 {robot.dof}", 400)
        link_ts = robot.fk(q_a)
        links = [[float(t[0, 3]), float(t[1, 3]), float(t[2, 3])] for t in link_ts]
        pose = pose_from_T(link_ts[-1])
        tool_spheres = []
        tool_viz = None
        if hasattr(robot, "tool_spheres"):
            tool_spheres = [
                {"xyz": c.tolist(), "radius": float(r)}
                for c, r in robot.tool_spheres(q_a)
            ]
        if hasattr(robot, "tool_viz"):
            tool_viz = robot.tool_viz(q_a)
        frame = {
            "q": q_a.tolist(),
            "links": links,
            "ee": links[-1],
            "pose": pose,
            "tool_spheres": tool_spheres,
            "tool_viz": tool_viz,
        }
        out = {
            "frames": [frame],
            "obstacles": self._scene_obstacles(),
            "tool": self.get_tool(),
            "tree": None,
            "success": True,
            "algorithm": "preview",
        }
        out.update(self._viz_meta())
        return out

    def path_fk(self, path: list[list[float]]) -> dict[str, Any]:
        """Batch FK for a joint path → frames + EE polyline (R8 / overlays)."""
        with self._lock:
            robot = self.robot
        if robot is None:
            raise ServiceError("model_not_loaded", "未加载机械臂模型", 400)
        if not path:
            raise ServiceError("validation_error", "path 不能为空", 400)
        frames: list[dict[str, Any]] = []
        ee: list[list[float]] = []
        for i, q in enumerate(path):
            q_a = np.asarray(q, dtype=float).reshape(-1)
            if q_a.size != robot.dof:
                raise ServiceError(
                    "validation_error",
                    f"path[{i}] 维度必须为 {robot.dof}，实际 {q_a.size}",
                    400,
                )
            fr = self._fk_frame(robot, q_a)
            frames.append(fr)
            ee.append(list(fr["ee"]))
        out: dict[str, Any] = {
            "ok": True,
            "n_waypoints": len(frames),
            "frames": frames,
            "path_frames": frames,
            "ee": ee,
            "obstacles": self._scene_obstacles(),
            "tool": self.get_tool(),
            "success": True,
            "algorithm": "path_fk",
            "kind": "path",
        }
        out.update(self._viz_meta())
        return out

    def joint_convert(
        self,
        *,
        direction: str,
        q: list[float] | None = None,
        path: list[list[float]] | None = None,
        joint_offset_rad: list[float] | None = None,
        joint_signs: list[float] | None = None,
    ) -> dict[str, Any]:
        """Convert joint vectors between machine and URDF spaces (R8 sync formula)."""
        meta = self._viz_meta()
        offsets = list(joint_offset_rad) if joint_offset_rad is not None else list(
            meta.get("joint_offset_rad") or []
        )
        signs = list(joint_signs) if joint_signs is not None else list(
            meta.get("joint_signs") or []
        )
        rows: list[list[float]]
        if path:
            rows = [[float(x) for x in row] for row in path]
        elif q is not None:
            rows = [[float(x) for x in q]]
        else:
            raise ServiceError("validation_error", "必须提供 q 或 path", 400)

        def _one(row: list[float]) -> list[float]:
            out: list[float] = []
            for i, qi in enumerate(row):
                off = float(offsets[i]) if i < len(offsets) else 0.0
                sign = float(signs[i]) if i < len(signs) else 1.0
                if direction == "machine_to_urdf":
                    out.append(sign * (float(qi) - off))
                elif direction == "urdf_to_machine":
                    out.append(sign * float(qi) + off)
                else:
                    raise ServiceError(
                        "validation_error",
                        f"未知 direction: {direction}",
                        400,
                    )
            return out

        converted = [_one(row) for row in rows]
        return {
            "ok": True,
            "direction": direction,
            "n": len(converted),
            "q": converted[0] if len(converted) == 1 else None,
            "path": converted,
            "joint_offset_rad": offsets,
            "joint_signs": signs,
            "formula": (
                "q_urdf=sign*(q_machine-offset)"
                if direction == "machine_to_urdf"
                else "q_machine=sign*q_urdf+offset"
            ),
            "mirror_y": bool(meta.get("mirror_y", False)),
            "joint_names": list(meta.get("joint_names") or []),
        }

    def get_trajectory_defaults(self) -> dict[str, Any]:
        with self._lock:
            return self.traj_defaults.to_dict()

    def set_trajectory_defaults(self, data: dict[str, Any]) -> dict[str, Any]:
        with self._lock:
            self.traj_defaults = self.traj_defaults.merged(data)
            return self.traj_defaults.to_dict()

    def _apply_path_geometry(
        self,
        result: PlanResult,
        checker: CollisionChecker,
        params: PlanParams,
    ) -> PlanResult:
        """R5: rewrite result.path (geometry only) before timed trajectory."""
        from arm_planner.trajectory.path_geometry import (
            PathOptimizeConfig,
            optimize_path_geometry,
        )

        if not result.success or not result.path or len(result.path) < 2:
            return result
        raw = [np.asarray(wp.q, dtype=float) for wp in result.path]
        cfg = PathOptimizeConfig.from_extra(
            params.extra,
            seed=int(params.seed if params.seed is not None else 0),
        )
        # Legacy: if path_optimize disabled but shortcut_rounds set, still allow bare shortcut.
        if not cfg.enabled:
            rounds = int((params.extra or {}).get("shortcut_rounds", 0) or 0)
            if rounds > 0 and len(raw) > 2:
                short = plan_common.shortcut_path(
                    checker,
                    raw,
                    float(params.collision_resolution),
                    rounds=rounds,
                )
                if len(short) < len(raw):
                    result.path = [JointState(p.tolist()) for p in short]
                    result.metrics = PathMetrics(
                        path_length=plan_common.path_length(short),
                        n_waypoints=len(short),
                        n_nodes=result.metrics.n_nodes,
                        n_iterations=result.metrics.n_iterations,
                        time_ms=result.metrics.time_ms,
                        success=True,
                        message=(result.metrics.message or "ok") + " · 已短路优化",
                    )
                    result.warnings = list(result.warnings or []) + [
                        f"路径短路 {len(raw)} → {len(short)} 路点"
                    ]
                with self._lock:
                    self.last_path_optimize = {
                        "ok": True,
                        "enabled": False,
                        "message": "path_optimize off · legacy shortcut only"
                        if rounds > 0
                        else "path_optimize off",
                    }
            else:
                with self._lock:
                    self.last_path_optimize = {
                        "ok": True,
                        "enabled": False,
                        "message": "path_optimize off",
                    }
            return result

        opt_path, report = optimize_path_geometry(
            checker,
            raw,
            float(params.collision_resolution),
            cfg,
        )
        with self._lock:
            self.last_path_optimize = report.to_dict()
        if report.ok:
            result.path = [JointState(p.tolist()) for p in opt_path]
            result.metrics = PathMetrics(
                path_length=report.after_length,
                n_waypoints=len(opt_path),
                n_nodes=result.metrics.n_nodes,
                n_iterations=result.metrics.n_iterations,
                time_ms=result.metrics.time_ms,
                success=True,
                message=(result.metrics.message or "ok") + " · R5 路径几何优化",
            )
        result.warnings = list(result.warnings or []) + [report.message]
        return result

    def _apply_traj_optimize(
        self,
        result: PlanResult,
        checker: CollisionChecker,
        params: PlanParams,
        *,
        robot: DHRobot,
    ) -> PlanResult:
        """R9: CHOMP-lite cost-field optimize after R5, before timed trajectory."""
        from arm_planner.trajectory.chomp import ChompConfig, optimize_trajectory_chomp

        if not result.success or not result.path or len(result.path) < 2:
            return result
        cfg = ChompConfig.from_extra(
            params.extra,
            seed=int(params.seed if params.seed is not None else 0),
        )
        if not cfg.enabled:
            with self._lock:
                self.last_traj_optimize = {
                    "ok": True,
                    "enabled": False,
                    "message": "traj_optimize off",
                }
            return result
        raw = [np.asarray(wp.q, dtype=float) for wp in result.path]
        opt_path, report = optimize_trajectory_chomp(
            robot,
            checker,
            raw,
            float(params.collision_resolution),
            cfg,
            scene=checker.scene,
        )
        with self._lock:
            self.last_traj_optimize = report.to_dict()
        if report.ok and report.enabled:
            result.path = [JointState(p.tolist()) for p in opt_path]
            result.metrics = PathMetrics(
                path_length=report.after_length,
                n_waypoints=len(opt_path),
                n_nodes=result.metrics.n_nodes,
                n_iterations=result.metrics.n_iterations,
                time_ms=result.metrics.time_ms,
                success=True,
                message=(result.metrics.message or "ok") + " · R9 CHOMP",
            )
        result.warnings = list(result.warnings or []) + [report.message]
        return result

    def optimize_last_path(
        self,
        *,
        path: Optional[list[list[float]]] = None,
        extra: Optional[dict[str, Any]] = None,
        collision_resolution: Optional[float] = None,
        regenerate_trajectory: bool = True,
    ) -> dict[str, Any]:
        """White-box R5: optimize given/last path; optionally re-time."""
        from arm_planner.trajectory.path_geometry import (
            PathOptimizeConfig,
            optimize_path_geometry,
        )

        with self._lock:
            robot = self.robot
            scene = self.scene
            plan = self.last_result
            defaults = self.defaults
        if robot is None:
            raise ServiceError("not_ready", "尚未加载构型", 400)
        if path is not None:
            raw = [np.asarray(p, dtype=float) for p in path]
        elif plan is not None and plan.path:
            raw = [np.asarray(wp.q, dtype=float) for wp in plan.path]
        else:
            raise ServiceError("not_found", "无路径可优化：请先规划或传入 path", 404)
        if len(raw) < 2:
            raise ServiceError("validation_error", "路径路点不足 2 个", 400)

        merged_extra = dict(defaults.extra or {})
        if extra:
            merged_extra.update(extra)
        # Force enable for explicit API call unless caller sets false.
        if "path_optimize" not in merged_extra:
            merged_extra["path_optimize"] = True
        seed = int(plan.seed_used if plan is not None else (defaults.seed or 0))
        cfg = PathOptimizeConfig.from_extra(merged_extra, seed=seed)
        res = float(
            collision_resolution
            if collision_resolution is not None
            else float(defaults.collision_resolution)
        )
        checker = CollisionChecker(robot, scene)
        opt_path, report = optimize_path_geometry(checker, raw, res, cfg)
        out = report.to_dict()
        out["path"] = [p.tolist() for p in opt_path]
        with self._lock:
            self.last_path_optimize = report.to_dict()
            if plan is not None and report.ok:
                plan.path = [JointState(p.tolist()) for p in opt_path]
                plan.metrics = PathMetrics(
                    path_length=report.after_length,
                    n_waypoints=len(opt_path),
                    n_nodes=plan.metrics.n_nodes,
                    n_iterations=plan.metrics.n_iterations,
                    time_ms=plan.metrics.time_ms,
                    success=plan.success,
                    message=(plan.metrics.message or "ok") + " · R5 路径几何优化",
                )
                plan.warnings = list(plan.warnings or []) + [report.message]
                self.last_result = plan
        if regenerate_trajectory and report.ok:
            try:
                traj = self.generate_trajectory(
                    auto_verify=True,
                    store=True,
                    require_collision_ok=True,
                )
                out["trajectory"] = {
                    "duration": traj.duration,
                    "n_samples": traj.n_samples,
                    "method": traj.method,
                }
            except ServiceError as exc:
                out["trajectory_error"] = exc.message
                if exc.code == "trajectory_collision" and plan is not None:
                    plan.success = False
                    plan.path = []
                    plan.metrics.success = False
                    plan.metrics.n_waypoints = 0
                    plan.metrics.path_length = 0.0
                    plan.metrics.message = "R5 后轨迹碰撞，已丢弃路径"
                    with self._lock:
                        self.last_result = plan
                        self.last_trajectory = None
            except Exception as exc:  # noqa: BLE001
                out["trajectory_error"] = str(exc)
        return out

    def get_last_path_optimize(self) -> dict[str, Any]:
        with self._lock:
            if self.last_path_optimize is None:
                raise ServiceError("not_found", "尚无路径几何优化报告", 404)
            return dict(self.last_path_optimize)

    def optimize_last_traj(
        self,
        *,
        path: Optional[list[list[float]]] = None,
        extra: Optional[dict[str, Any]] = None,
        collision_resolution: Optional[float] = None,
        regenerate_trajectory: bool = True,
    ) -> dict[str, Any]:
        """White-box R9: CHOMP-lite on given/last path; optionally re-time."""
        from arm_planner.trajectory.chomp import ChompConfig, optimize_trajectory_chomp

        with self._lock:
            robot = self.robot
            scene = self.scene
            plan = self.last_result
            defaults = self.defaults
        if robot is None:
            raise ServiceError("not_ready", "尚未加载构型", 400)
        if path is not None:
            raw = [np.asarray(p, dtype=float) for p in path]
        elif plan is not None and plan.path:
            raw = [np.asarray(wp.q, dtype=float) for wp in plan.path]
        else:
            raise ServiceError("not_found", "无路径可优化：请先规划或传入 path", 404)
        if len(raw) < 2:
            raise ServiceError("validation_error", "路径路点不足 2 个", 400)

        merged_extra = dict(defaults.extra or {})
        if extra:
            merged_extra.update(extra)
        if "traj_optimize" not in merged_extra:
            merged_extra["traj_optimize"] = True
        seed = int(plan.seed_used if plan is not None else (defaults.seed or 0))
        cfg = ChompConfig.from_extra(merged_extra, seed=seed)
        cfg.enabled = True
        res = float(
            collision_resolution
            if collision_resolution is not None
            else float(defaults.collision_resolution)
        )
        checker = CollisionChecker(robot, scene)
        opt_path, report = optimize_trajectory_chomp(
            robot, checker, raw, res, cfg, scene=scene
        )
        out = report.to_dict()
        out["path"] = [p.tolist() for p in opt_path]
        with self._lock:
            self.last_traj_optimize = report.to_dict()
            if plan is not None and report.ok:
                plan.path = [JointState(p.tolist()) for p in opt_path]
                plan.metrics = PathMetrics(
                    path_length=report.after_length,
                    n_waypoints=len(opt_path),
                    n_nodes=plan.metrics.n_nodes,
                    n_iterations=plan.metrics.n_iterations,
                    time_ms=plan.metrics.time_ms,
                    success=plan.success,
                    message=(plan.metrics.message or "ok") + " · R9 CHOMP",
                )
                plan.warnings = list(plan.warnings or []) + [report.message]
                self.last_result = plan
        if regenerate_trajectory and report.ok:
            try:
                traj = self.generate_trajectory(
                    auto_verify=True,
                    store=True,
                    require_collision_ok=True,
                )
                out["trajectory"] = {
                    "duration": traj.duration,
                    "n_samples": traj.n_samples,
                    "method": traj.method,
                }
            except ServiceError as exc:
                out["trajectory_error"] = exc.message
            except Exception as exc:  # noqa: BLE001
                out["trajectory_error"] = str(exc)
        return out

    def get_last_traj_optimize(self) -> dict[str, Any]:
        with self._lock:
            if self.last_traj_optimize is None:
                raise ServiceError("not_found", "尚无 R9 轨迹优化报告", 404)
            return dict(self.last_traj_optimize)

    def topp_retime_last(
        self,
        *,
        path: Optional[list[list[float]]] = None,
        params: Optional[dict[str, Any]] = None,
        include_samples: bool = False,
    ) -> dict[str, Any]:
        """White-box G9 TOPP-lite retime (fixed geometry). Delegates to g9 module."""
        from arm_planner.gplus import g9_trajopt_stub

        body = dict(params or {})
        if path is not None:
            body["path"] = path
        result = g9_trajopt_stub.run(self, params=body)
        out = result.to_dict() if hasattr(result, "to_dict") else {
            "ok": bool(getattr(result, "ok", False)),
            "module_id": "G9",
            "report": getattr(result, "report", None),
            "error": getattr(result, "error", None),
            "warnings": list(getattr(result, "warnings", None) or []),
        }
        if include_samples and bool(body.get("store", True)) and not bool(
            body.get("compare_only", False)
        ):
            traj = self.last_trajectory
            if traj is not None and getattr(traj, "method", "") in (
                "topp_lite",
                "topp_torque",
            ):
                out["trajectory"] = traj.to_dict(include_samples=True)
        elif getattr(self, "last_trajectory", None) is not None and out.get("ok"):
            traj = self.last_trajectory
            rep = out.get("report") or {}
            if rep.get("stored") and traj is not None:
                out["trajectory"] = {
                    "method": traj.method,
                    "duration": traj.duration,
                    "n_samples": traj.n_samples,
                }
        return out

    def get_last_topp_retime(self) -> dict[str, Any]:
        with self._lock:
            snap = getattr(self, "last_g9_topp", None)
            if not isinstance(snap, dict):
                raise ServiceError("not_found", "尚无 G9 TOPP 重赋时报告", 404)
            return dict(snap)

    def restore_g9_baseline(self) -> dict[str, Any]:
        """Restore last_trajectory snapped before the most recent G9 TOPP store."""
        from arm_planner.gplus import g9_trajopt_stub

        result = g9_trajopt_stub.run(self, params={"restore_baseline": True})
        if hasattr(result, "to_dict"):
            return result.to_dict()
        return {
            "ok": bool(getattr(result, "ok", False)),
            "module_id": "G9",
            "report": getattr(result, "report", None),
            "error": getattr(result, "error", None),
        }

    def compare_path_optimizers(
        self,
        start: list[float],
        goal: list[float],
        params_override: Optional[dict[str, Any]] = None,
        *,
        activate: str = "r5_r9",
    ) -> dict[str, Any]:
        """Run baseline / R5 / R5+R9 with the same seed for GUI overlay compare.

        Does not rely on GUI checkboxes: each variant forces its own
        ``path_optimize`` / ``traj_optimize``. The variant named by ``activate``
        is published as ``last_result`` (+ timed traj when possible) for playback.
        """
        from arm_planner.robot.pose_math import pose_from_T
        from arm_planner.trajectory.path_geometry import corner_cost

        base = dict(params_override or {})
        extra0 = dict(base.get("extra") or {})
        seed = int(base.get("seed") if base.get("seed") is not None else 7)
        base.setdefault("algorithm", "bi_rrt")
        base.setdefault("max_iterations", 15000)
        base.setdefault("timeout_s", 60)
        base["seed"] = seed

        specs = [
            (
                "baseline",
                "基线 · 无 R5/R9",
                {"path_optimize": False, "traj_optimize": False},
                0x94a3b8,
            ),
            (
                "r5",
                "仅 R5 · 路径几何",
                {"path_optimize": True, "traj_optimize": False},
                0x3dd6c6,
            ),
            (
                "r5_r9",
                "R5 + R9 · 几何+代价场",
                {
                    "path_optimize": True,
                    "traj_optimize": {
                        "enabled": True,
                        "n_points": 48,
                        "max_iters": 40,
                        "w_obstacle": 12.0,
                        "obstacle_epsilon_m": 0.10,
                    },
                },
                0xf0b429,
            ),
        ]

        variants: list[dict[str, Any]] = []
        results: dict[str, Any] = {}
        for vid, label, force_extra, color in specs:
            extra = dict(extra0)
            extra.update(force_extra)
            extra.setdefault("collision_replan_attempts", 5)
            ov = dict(base)
            ov["extra"] = extra
            result = self.run_plan(start, goal, ov)
            results[vid] = result
            path_q: list[list[float]] = []
            ee: list[list[float]] = []
            corner = 0.0
            if result.success and result.path:
                path_q = [list(wp.q) for wp in result.path]
                arr = [np.asarray(wp.q, dtype=float) for wp in result.path]
                corner = float(corner_cost(arr))
                with self._lock:
                    robot = self.robot
                if robot is not None:
                    for q in arr:
                        pose = pose_from_T(robot.endeffector(q))
                        ee.append([float(x) for x in pose["xyz"]])
            variants.append(
                {
                    "id": vid,
                    "label": label,
                    "color": int(color),
                    "success": bool(result.success),
                    "message": (result.metrics.message if result.metrics else "") or "",
                    "n_waypoints": int(result.metrics.n_waypoints) if result.metrics else 0,
                    "path_length": float(result.metrics.path_length)
                    if result.metrics
                    else 0.0,
                    "corner": corner,
                    "path": path_q,
                    "ee": ee,
                    "path_optimize_report": dict(self.last_path_optimize or {})
                    if vid != "baseline"
                    else {"enabled": False, "message": "off"},
                    "traj_optimize_report": dict(self.last_traj_optimize or {})
                    if vid == "r5_r9"
                    else {"enabled": False, "message": "off"},
                }
            )

        act = activate if activate in results else "r5_r9"
        if act not in results or not results[act].success:
            for fallback in ("r5", "baseline", "r5_r9"):
                if fallback in results and results[fallback].success:
                    act = fallback
                    break
        active_result = results.get(act)
        traj_info = None
        if active_result is not None and active_result.success:
            with self._lock:
                self.last_result = active_result
            try:
                traj = self.generate_trajectory(
                    result=active_result,
                    auto_verify=True,
                    store=True,
                    require_collision_ok=True,
                )
                traj_info = {
                    "duration": traj.duration,
                    "n_samples": traj.n_samples,
                    "method": traj.method,
                }
            except ServiceError as exc:
                traj_info = {"error": exc.message}
            except Exception as exc:  # noqa: BLE001
                traj_info = {"error": str(exc)}

        out = {
            "ok": any(v["success"] for v in variants),
            "seed": seed,
            "activate": act,
            "variants": variants,
            "active_trajectory": traj_info,
            "message": (
                "对比完成：灰=基线折线 · 青=R5 短路 · 琥珀=R5+R9 加密光滑"
            ),
        }
        with self._lock:
            self.last_optimize_compare = {
                k: v for k, v in out.items() if k != "variants"
            }
            self.last_optimize_compare["variants"] = [
                {kk: vv for kk, vv in v.items() if kk != "path"} for v in variants
            ]
        return out

    def get_last_optimize_compare(self) -> dict[str, Any]:
        with self._lock:
            if self.last_optimize_compare is None:
                raise ServiceError("not_found", "尚无优化对比结果", 404)
            return dict(self.last_optimize_compare)

    def generate_trajectory(
        self,
        *,
        result: Optional[PlanResult] = None,
        params_override: Optional[dict[str, Any]] = None,
        path: Optional[list[list[float]]] = None,
        auto_verify: bool = True,
        verify_stride: int = 1,
        store: bool = True,
        require_collision_ok: bool = False,
    ) -> TimedTrajectory:
        """
        Path → timed trajectory on the same joint polyline, then optionally
        collision-verify the timed samples (what the canvas plays).

        When ``require_collision_ok`` and verify fails: do not keep a colliding
        trajectory as the published last_trajectory (cleared if ``store``).
        """
        with self._lock:
            plan = result or self.last_result
            traj_defaults = self.traj_defaults

        if path is not None:
            waypoints = path
            job_id = plan.job_id if plan else ""
        else:
            if plan is None or not plan.path:
                raise ServiceError("not_found", "尚无规划路径可生成轨迹", 404)
            if not plan.success:
                raise ServiceError("validation_error", "规划未成功，无法生成轨迹", 400)
            waypoints = [list(wp.q) for wp in plan.path]
            job_id = plan.job_id

        if len(waypoints) < 2:
            raise ServiceError("validation_error", "路径路点不足 2 个", 400)

        try:
            traj = generate_timed_trajectory(
                waypoints,
                job_id=job_id,
                params=traj_defaults,
                params_override=params_override,
            )
        except ValueError as exc:
            raise ServiceError("validation_error", str(exc), 400) from exc

        # Temporarily publish so verify/L1 can read samples from last_trajectory.
        with self._lock:
            prev_traj = self.last_trajectory
            prev_verify = self.last_trajectory_verify
            prev_exec = self.last_executability
            self.last_trajectory = traj
            self.last_trajectory_verify = None
            self.last_executability = None

        def _restore_prev() -> None:
            with self._lock:
                self.last_trajectory = prev_traj
                self.last_trajectory_verify = prev_verify
                self.last_executability = prev_exec

        try:
            if auto_verify:
                verify = self.verify_trajectory_collision(
                    source="timed",
                    check_segments=True,
                    stride=max(1, int(verify_stride)),
                    max_samples=0,
                    store=True,
                    attach_to_traj=True,
                    triggered_by="auto",
                )
                traj.collision_verify = dict(verify)
                n_hit = int(verify.get("collision_count") or 0)
                if verify.get("ok"):
                    note = (
                        f"轨迹碰撞复核通过：timed 采样 {verify.get('points_checked')} 点"
                        f" + 邻接段 {verify.get('segments_checked')} 条"
                    )
                else:
                    note = (
                        f"轨迹碰撞复核未通过：{n_hit} 处"
                        f"（检的是播放采样/邻接段，不是规划稀疏路点本身）"
                    )
                traj.warnings = [
                    w
                    for w in (traj.warnings or [])
                    if not str(w).startswith("轨迹碰撞复核")
                ] + [note]
                if require_collision_ok and not verify.get("ok"):
                    with self._lock:
                        # Never leave a colliding trajectory as the published one.
                        if store:
                            self.last_trajectory = None
                            # Keep verify so GUI can list why it was rejected.
                            self.last_trajectory_verify = dict(verify)
                            self.last_executability = None
                        else:
                            # Replan attempts (store=False): do not clobber prior
                            # good verify / traj with a rejected candidate.
                            self.last_trajectory = prev_traj
                            self.last_trajectory_verify = prev_verify
                            self.last_executability = prev_exec
                    raise ServiceError(
                        "trajectory_collision",
                        note,
                        409,
                        detail=dict(verify),
                    )
                # L1 only when publishing; store=False retries skip to avoid clobbering.
                if store:
                    exec_rep = self.check_trajectory_executability(
                        include_tt=False,
                        store=True,
                        triggered_by="auto",
                    )
                    if exec_rep.get("ok"):
                        enote = (
                            f"可执行性 L1 通过：peak|qd|="
                            f"{(exec_rep.get('peaks') or {}).get('qd_max_rad_s')} rad/s"
                        )
                    else:
                        codes = sorted(
                            {
                                str(f.get("code"))
                                for f in (exec_rep.get("faults") or [])
                                if f.get("code")
                            }
                        )
                        enote = f"可执行性 L1 未通过：{','.join(codes) or 'faults'}"
                    traj.warnings = [
                        w
                        for w in (traj.warnings or [])
                        if not str(w).startswith("可执行性 L1")
                    ] + [enote]
            if not store:
                _restore_prev()
        except ServiceError:
            raise
        except Exception:
            if not store:
                _restore_prev()
            raise
        return traj

    def get_last_trajectory(self, include_samples: bool = True) -> dict[str, Any]:
        with self._lock:
            traj = self.last_trajectory
            verify = self.last_trajectory_verify
            exec_rep = self.last_executability
        if traj is None:
            raise ServiceError("not_found", "尚无时间轨迹（请先规划成功或调用生成接口）", 404)
        out = traj.to_dict(include_samples=include_samples)
        if "collision_verify" not in out and verify is not None:
            out["collision_verify"] = dict(verify)
        if "executability" not in out and exec_rep is not None:
            out["executability"] = dict(exec_rep)
        return out

    def get_last_trajectory_verify(self) -> dict[str, Any]:
        """Return last collision-verify report without re-running checks."""
        with self._lock:
            verify = self.last_trajectory_verify
            traj = self.last_trajectory
        if verify is None:
            # Fall back to verify attached on trajectory object
            if traj is not None and isinstance(traj.collision_verify, dict):
                verify = dict(traj.collision_verify)
        if verify is None:
            raise ServiceError(
                "not_found",
                "尚无轨迹碰撞复核结果（请先生成轨迹或调用 verify）",
                404,
            )
        return {"ok": True, "collision_verify": dict(verify)}

    def check_trajectory_executability(
        self,
        *,
        v_lim: float | list[float] | None = None,
        a_lim: float | list[float] | None = None,
        j_lim: float | None = None,
        tol_frac: float = 0.02,
        strict_jerk: Optional[bool] = None,
        include_tt: bool = False,
        adapter_id: Optional[str] = None,
        tt_t: Optional[float] = None,
        max_delta_deg: Optional[float] = None,
        stream_max_rad_s: Optional[float] = None,
        store: bool = True,
        triggered_by: str = "manual",
    ) -> dict[str, Any]:
        """R3: vel/acc/jerk (+ optional EC TT) executability on last trajectory."""
        from arm_planner.trajectory.executability import check_executability

        with self._lock:
            traj = self.last_trajectory
            robot = self.robot
        if traj is None or not traj.samples:
            raise ServiceError("not_found", "尚无时间轨迹可做可执行性检查", 404)

        q_min = list(robot.q_min) if robot is not None else None
        q_max = list(robot.q_max) if robot is not None else None

        # Explicit j_lim in request → hard-fail jerk; else warn-only (trapezoid spikes).
        if strict_jerk is None:
            strict_jerk = j_lim is not None

        aid = adapter_id
        tt_kwargs: dict[str, Any] = {
            "tt_t": 0.008,
            "max_delta_deg": 2.0,
            "stream_max_rad_s": 0.5,
            "joint_offset_rad": [0.0] * 6,
            "joint_signs": [1.0] * 6,
        }
        if include_tt:
            adapter = self.materialize_execution_adapter(
                adapter_id or "ec616_tt",
                tt_t=tt_t,
                max_delta_deg=max_delta_deg,
                stream_max_rad_s=stream_max_rad_s,
            )
            aid = getattr(adapter, "id", aid or "ec616_tt")
            tt_kwargs = {
                "tt_t": float(getattr(adapter, "tt_t", 0.008)),
                "max_delta_deg": float(getattr(adapter, "max_delta_deg", 2.0)),
                "stream_max_rad_s": float(getattr(adapter, "stream_max_rad_s", 0.5)),
                "joint_offset_rad": list(
                    getattr(adapter, "joint_offset_rad", None) or [0.0] * 6
                ),
                "joint_signs": list(
                    getattr(adapter, "joint_signs", None) or [1.0] * 6
                ),
            }
            if tt_t is not None:
                tt_kwargs["tt_t"] = float(tt_t)
            if max_delta_deg is not None:
                tt_kwargs["max_delta_deg"] = float(max_delta_deg)
            if stream_max_rad_s is not None:
                tt_kwargs["stream_max_rad_s"] = float(stream_max_rad_s)

        report = check_executability(
            traj,
            q_min=q_min,
            q_max=q_max,
            v_lim=v_lim,
            a_lim=a_lim,
            j_lim=j_lim,
            tol_frac=tol_frac,
            strict_jerk=bool(strict_jerk),
            include_tt=include_tt,
            adapter_id=aid,
            **tt_kwargs,
        )
        report["triggered_by"] = triggered_by
        report["auto"] = triggered_by == "auto"
        if store:
            with self._lock:
                self.last_executability = report
                if self.last_trajectory is not None:
                    self.last_trajectory.executability = report
        return report

    def get_last_executability(self) -> dict[str, Any]:
        """Return cached R3 executability report without re-running."""
        with self._lock:
            rep = self.last_executability
            traj = self.last_trajectory
        if rep is None and traj is not None and isinstance(traj.executability, dict):
            rep = dict(traj.executability)
        if rep is None:
            raise ServiceError(
                "not_found",
                "尚无可执行性检查结果（请先生成轨迹或 POST …/executability）",
                404,
            )
        return dict(rep)

    def export_plan_json(
        self,
        *,
        job_id: Optional[str] = None,
        include_trajectory: bool = True,
        include_samples: bool = False,
    ) -> dict[str, Any]:
        """Write last PlanResult (+ optional trajectory) to user exports dir."""
        import json
        from datetime import datetime, timezone

        from arm_planner.paths import ensure_user_dirs

        with self._lock:
            result = self.last_result
            traj = self.last_trajectory
            verify = self.last_trajectory_verify
        if result is None:
            raise ServiceError("not_found", "尚无规划结果", 404)
        if job_id and job_id != result.job_id:
            raise ServiceError("not_found", "job_id 不匹配最近结果", 404)
        dirs = ensure_user_dirs()
        out_dir = Path(dirs["exports"]) / result.job_id
        out_dir.mkdir(parents=True, exist_ok=True)
        payload: dict[str, Any] = {
            "exported_at": datetime.now(timezone.utc).isoformat(),
            "plan": result.to_dict(),
        }
        if include_trajectory and traj is not None:
            tdict = traj.to_dict(include_samples=include_samples)
            if "collision_verify" not in tdict and verify is not None:
                tdict["collision_verify"] = dict(verify)
            payload["trajectory"] = tdict
        path = out_dir / "plan.json"
        path.write_text(
            json.dumps(payload, ensure_ascii=False, indent=2),
            encoding="utf-8",
        )
        return {
            "ok": True,
            "job_id": result.job_id,
            "path": str(path),
            "include_trajectory": bool(include_trajectory and traj is not None),
            "include_samples": bool(include_samples),
        }

    def export_demo_pack(self, *, job_id: Optional[str] = None) -> dict[str, Any]:
        """Zip plan JSON (+ optional PNG views + latest playback MP4) for handoff."""
        import zipfile
        from datetime import datetime

        from arm_planner.paths import ensure_user_dirs
        from arm_planner.adapters.matplotlib_export import export_plan_pngs

        meta_json = self.export_plan_json(
            job_id=job_id, include_trajectory=True, include_samples=False
        )
        with self._lock:
            result = self.last_result
        if result is None:
            raise ServiceError("not_found", "尚无规划结果", 404)
        exports = Path(ensure_user_dirs()["exports"])
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        robot = getattr(result, "robot_name", None) or (
            getattr(self.robot, "name", None) if self.robot else "arm"
        )
        safe = "".join(c if c.isalnum() or c in "-_" else "_" for c in str(robot))
        zip_path = exports / f"{safe}_{stamp}_demo_pack.zip"
        members: list[str] = []
        with zipfile.ZipFile(zip_path, "w", compression=zipfile.ZIP_DEFLATED) as zf:
            plan_path = Path(meta_json["path"])
            if plan_path.is_file():
                zf.write(plan_path, arcname="plan.json")
                members.append("plan.json")
            try:
                pngs = export_plan_pngs(result, views=["workspace", "joints"])
                for _name, p in (pngs or {}).items():
                    fp = Path(p)
                    if fp.is_file():
                        zf.write(fp, arcname=fp.name)
                        members.append(fp.name)
            except Exception:  # noqa: BLE001
                pass
            # Prefer playback matching this job id
            vids = sorted(
                exports.glob(f"{result.job_id}*_playback.mp4"),
                key=lambda p: p.stat().st_mtime,
                reverse=True,
            )
            if not vids:
                vids = sorted(
                    exports.glob("*_playback.mp4"),
                    key=lambda p: p.stat().st_mtime,
                    reverse=True,
                )[:1]
            if vids:
                zf.write(vids[0], arcname=vids[0].name)
                members.append(vids[0].name)
            readme = (
                "Arm Planner demo pack\n"
                f"robot={robot}\n"
                f"job_id={result.job_id}\n"
                f"exported={stamp}\n"
                "Contents: plan.json, optional PNG views, optional playback MP4.\n"
            )
            zf.writestr("README.txt", readme)
            members.append("README.txt")
        return {
            "ok": True,
            "job_id": result.job_id,
            "path": str(zip_path.resolve()),
            "members": members,
            "size_bytes": zip_path.stat().st_size if zip_path.is_file() else 0,
        }

    def _execution_adapters(self) -> dict[str, Any]:
        """id → adapter instance (preview-capable; live gated per adapter)."""
        from arm_planner.adapters.registry import build_adapter, known_adapter_ids

        return {aid: build_adapter(aid) for aid in known_adapter_ids()}

    def profile_adapter_binding(self) -> Optional[dict[str, Any]]:
        from arm_planner.runtime.profiles import get_profile_meta

        pid = self.current_profile_id
        if not pid:
            return None
        meta = get_profile_meta(pid) or {}
        raw = meta.get("adapter")
        return raw if isinstance(raw, dict) and raw.get("adapter_id") else None

    def materialize_execution_adapter(
        self,
        adapter_id: Optional[str] = None,
        **opts: Any,
    ) -> Any:
        """Build adapter: explicit id, else uploaded profile binding, else cs66_servoj."""
        from arm_planner.adapters.registry import build_adapter, known_adapter_ids

        binding = self.profile_adapter_binding() or {}
        requested = str(adapter_id).strip() if adapter_id else ""
        aid = requested or str(binding.get("adapter_id") or "cs66_servoj")
        known = known_adapter_ids()
        if aid not in known:
            raise ServiceError(
                "not_found",
                f"未知 adapter：{aid}；可选 {known}",
                404,
            )
        merged: dict[str, Any] = {}
        if (not requested) or binding.get("adapter_id") == aid:
            for key, value in binding.items():
                if key != "adapter_id" and value is not None:
                    merged[key] = value
        for key, value in opts.items():
            if value is not None:
                merged[key] = value
        return build_adapter(aid, **merged)

    def list_execution_adapters(self) -> dict[str, Any]:
        from arm_planner.adapters.execution import adapter_catalog_entry

        items = [
            adapter_catalog_entry(a) for a in self._execution_adapters().values()
        ]
        binding = self.profile_adapter_binding()
        out: dict[str, Any] = {"adapters": items, "default": "cs66_servoj"}
        if binding:
            out["profile_adapter"] = binding
            out["default"] = str(binding.get("adapter_id") or out["default"])
        return out

    def preview_execution_adapter(
        self,
        adapter_id: Optional[str] = None,
        *,
        include_commands: bool = True,
        max_commands: int = 80,
        seed_joints_rad: Optional[list[float]] = None,
        servoj_time: Optional[float] = None,
        tt_t: Optional[float] = None,
        max_delta_deg: Optional[float] = None,
        stream_max_rad_s: Optional[float] = None,
        blend_radius: Optional[float] = None,
        waypoint_stride: Optional[int] = None,
    ) -> dict[str, Any]:
        """Translate last TimedTrajectory through a vendor adapter (no hardware)."""
        with self._lock:
            traj = self.last_trajectory
        if traj is None or not traj.samples:
            raise ServiceError(
                "not_found",
                "尚无时间轨迹可翻译（请先规划成功并生成轨迹）",
                404,
            )
        adapter = self.materialize_execution_adapter(
            adapter_id,
            servoj_time=servoj_time,
            tt_t=tt_t,
            max_delta_deg=max_delta_deg,
            stream_max_rad_s=stream_max_rad_s,
            blend_radius=blend_radius,
            waypoint_stride=waypoint_stride,
        )
        try:
            return adapter.translate(
                traj,
                include_commands=include_commands,
                max_commands=max(8, int(max_commands)),
                seed_joints_rad=seed_joints_rad,
            )
        except ValueError as exc:
            raise ServiceError("validation_error", str(exc), 400) from exc

    def play_execution(
        self,
        adapter_id: str = "cs66_servoj",
        *,
        dry_run: bool = True,
        thresholds: Optional[dict[str, Any]] = None,
        mock: Optional[dict[str, Any]] = None,
        servoj_time: Optional[float] = None,
        blend_radius: Optional[float] = None,
        waypoint_stride: Optional[int] = None,
        require_collision_ok: bool = True,
    ) -> dict[str, Any]:
        """Start open-loop play + tracking monitor (default Mock / dry_run)."""
        from arm_planner.adapters.session import get_execution_session

        if not dry_run:
            raise ServiceError(
                "live_not_enabled",
                "真机 play 尚未接线；请使用 dry_run=true（Mock 试运行）",
                501,
            )

        preview = self.preview_execution_adapter(
            adapter_id,
            include_commands=True,
            max_commands=20000,
            servoj_time=servoj_time,
            blend_radius=blend_radius,
            waypoint_stride=waypoint_stride,
        )
        if require_collision_ok:
            cv = (preview.get("source") or {}).get("collision_verify_ok")
            if cv is False:
                raise ServiceError(
                    "trajectory_collision",
                    "最近轨迹碰撞复核未通过，已禁止播放（请重新规划）",
                    409,
                    detail={"collision_verify_ok": False},
                )

        commands = list(preview.get("commands") or [])
        limits = None
        with self._lock:
            robot = self.robot
        if robot is not None and getattr(robot, "q_min", None) is not None:
            try:
                qmin = list(robot.q_min)[:6]
                qmax = list(robot.q_max)[:6]
                limits = [(float(lo), float(hi)) for lo, hi in zip(qmin, qmax)]
            except Exception:
                limits = None

        session = get_execution_session()
        try:
            status = session.start(
                commands=commands,
                adapter_id=str((preview or {}).get("adapter_id") or adapter_id or "cs66_servoj"),
                dry_run=True,
                thresholds=thresholds,
                mock=mock,
                meta={"preview_summary": preview.get("summary")},
                joint_limits_rad=limits,
            )
        except RuntimeError as exc:
            raise ServiceError("conflict", str(exc), 409) from exc
        except ValueError as exc:
            raise ServiceError("validation_error", str(exc), 400) from exc
        return {
            "ok": True,
            "dry_run": True,
            "adapter_id": adapter_id,
            "status": status,
            "why": (
                "Mock 开环试运行：按命令流节拍下发，并用 MockFeedback 对照误差；"
                "异常仅 stop，不在线改轨迹"
            ),
        }

    def stop_execution(self, reason: str = "USER_ABORT") -> dict[str, Any]:
        from arm_planner.adapters.session import get_execution_session

        status = get_execution_session().stop(reason or "USER_ABORT")
        return {"ok": True, "status": status}

    def execution_status(self) -> dict[str, Any]:
        from arm_planner.adapters.session import get_execution_session

        return {"ok": True, "status": get_execution_session().get_status()}

    def export_execution_contract(
        self,
        adapter_id: Optional[str] = None,
        *,
        servoj_time: Optional[float] = None,
        tt_t: Optional[float] = None,
        max_delta_deg: Optional[float] = None,
        stream_max_rad_s: Optional[float] = None,
        blend_radius: Optional[float] = None,
        waypoint_stride: Optional[int] = None,
        max_commands: int = 20000,
        require_executable: bool = False,
    ) -> dict[str, Any]:
        """Pull-mode: export nominal command contract for the arm client."""
        from arm_planner.adapters.tracking import nominal_from_commands

        exec_rep = None
        if require_executable:
            binding = self.profile_adapter_binding() or {}
            aid = str(adapter_id or binding.get("adapter_id") or "").strip()
            include_tt = aid == "ec616_tt"
            exec_rep = self.check_trajectory_executability(
                include_tt=include_tt,
                adapter_id=aid or None,
                tt_t=tt_t,
                max_delta_deg=max_delta_deg,
                stream_max_rad_s=stream_max_rad_s,
                store=True,
                triggered_by="export_gate",
            )
            if not exec_rep.get("ok"):
                codes = sorted(
                    {
                        str(f.get("code"))
                        for f in (exec_rep.get("faults") or [])
                        if f.get("code")
                    }
                )
                raise ServiceError(
                    "not_executable",
                    "轨迹未通过可执行性检查："
                    + (",".join(codes) if codes else "见 executability"),
                    409,
                    detail={"executability": exec_rep},
                )

        preview = self.preview_execution_adapter(
            adapter_id,
            include_commands=True,
            max_commands=max(8, int(max_commands)),
            servoj_time=servoj_time,
            tt_t=tt_t,
            max_delta_deg=max_delta_deg,
            stream_max_rad_s=stream_max_rad_s,
            blend_radius=blend_radius,
            waypoint_stride=waypoint_stride,
        )
        commands = list(preview.get("commands") or [])
        nominal = nominal_from_commands(commands)
        with self._lock:
            traj = self.last_trajectory
            cached_exec = self.last_executability
        out: dict[str, Any] = {
            "ok": True,
            "mode": "pull_export",
            "adapter_id": adapter_id,
            "job_id": getattr(traj, "job_id", None) if traj else None,
            "commands": commands,
            "nominal": nominal,
            "n_commands": len(commands),
            "n_nominal": len(nominal),
            "summary": preview.get("summary"),
            "source": preview.get("source"),
            "why": (
                "拉模式契约：客户端取走 commands/nominal，本地执行并记录实测，"
                "再 POST /api/execution/sessions/analyze 交卷"
            ),
        }
        # G7 (and future templates) stamp a contract dialect/version for Client.
        cv = getattr(self, "last_contract_version", None)
        if cv:
            out["contract_version"] = cv
            g7 = getattr(self, "last_g7_template", None)
            if isinstance(g7, dict):
                out["segment_sequence"] = g7.get("sequence")
                out["segment_gate"] = g7.get("gate")
        if exec_rep is not None:
            out["executability"] = exec_rep
            out["require_executable"] = True
        elif cached_exec is not None:
            out["executability"] = {
                "ok": cached_exec.get("ok"),
                "n_faults": cached_exec.get("n_faults"),
                "cached": True,
            }
        return out

    def analyze_execution_session(
        self,
        *,
        measured: list[dict[str, Any]],
        nominal: Optional[list[dict[str, Any]]] = None,
        adapter_id: str = "cs66_servoj",
        thresholds: Optional[dict[str, Any]] = None,
        stop_reason: Optional[str] = None,
        servoj_time: Optional[float] = None,
        blend_radius: Optional[float] = None,
        waypoint_stride: Optional[int] = None,
        meta: Optional[dict[str, Any]] = None,
    ) -> dict[str, Any]:
        """Pull-mode: analyze a completed client-recorded session."""
        from arm_planner.adapters.tracking import (
            analyze_tracking,
            nominal_from_commands,
        )

        if not measured:
            raise ServiceError("validation_error", "measured 不能为空", 400)
        nom = list(nominal or [])
        if not nom:
            exported = self.export_execution_contract(
                adapter_id,
                servoj_time=servoj_time,
                blend_radius=blend_radius,
                waypoint_stride=waypoint_stride,
            )
            nom = list(exported.get("nominal") or [])
        if not nom:
            raise ServiceError("validation_error", "无名义轨迹可对照", 400)
        report = analyze_tracking(
            nom,
            measured,
            thresholds=thresholds,
            stop_reason=stop_reason,
            meta={"mode": "pull", "adapter_id": adapter_id, **(meta or {})},
        )
        return {
            "ok": True,
            "mode": "pull_analyze",
            "adapter_id": adapter_id,
            "n_nominal": len(nom),
            "n_measured": len(measured),
            "report": report,
        }

    def open_tracking_session(
        self,
        adapter_id: str = "cs66_servoj",
        *,
        thresholds: Optional[dict[str, Any]] = None,
        servoj_time: Optional[float] = None,
        blend_radius: Optional[float] = None,
        waypoint_stride: Optional[int] = None,
        include_commands: bool = True,
    ) -> dict[str, Any]:
        """Push-mode: open a session bound to current exported nominal."""
        from arm_planner.adapters.tracking import get_tracking_store

        exported = self.export_execution_contract(
            adapter_id,
            servoj_time=servoj_time,
            blend_radius=blend_radius,
            waypoint_stride=waypoint_stride,
        )
        store = get_tracking_store()
        snap = store.create(
            nominal=exported.get("nominal") or [],
            commands=exported.get("commands") if include_commands else [],
            adapter_id=adapter_id,
            thresholds=thresholds,
            meta={"job_id": exported.get("job_id")},
        )
        return {
            "ok": True,
            "mode": "push",
            "session": snap,
            "nominal": exported.get("nominal"),
            "commands": exported.get("commands") if include_commands else None,
            "why": (
                "推模式：客户端边执行边上送 telemetry，完成后 complete 得到同一套 report"
            ),
        }

    def push_tracking_telemetry(
        self, session_id: str, frames: list[dict[str, Any]]
    ) -> dict[str, Any]:
        from arm_planner.adapters.tracking import get_tracking_store

        try:
            snap = get_tracking_store().append_telemetry(session_id, frames)
        except KeyError as exc:
            raise ServiceError("not_found", f"未知 session：{session_id}", 404) from exc
        except RuntimeError as exc:
            raise ServiceError("conflict", str(exc), 409) from exc
        return {"ok": True, "session": snap}

    def get_tracking_session(self, session_id: str) -> dict[str, Any]:
        from arm_planner.adapters.tracking import get_tracking_store

        snap = get_tracking_store().snapshot(session_id)
        if snap is None:
            raise ServiceError("not_found", f"未知 session：{session_id}", 404)
        return {"ok": True, "session": snap}

    def complete_tracking_session(
        self,
        session_id: str,
        *,
        stop_reason: Optional[str] = None,
        measured: Optional[list[dict[str, Any]]] = None,
    ) -> dict[str, Any]:
        from arm_planner.adapters.tracking import get_tracking_store

        try:
            out = get_tracking_store().complete(
                session_id,
                stop_reason=stop_reason,
                extra_measured=measured,
            )
        except KeyError as exc:
            raise ServiceError("not_found", f"未知 session：{session_id}", 404) from exc
        return {"ok": True, "mode": "push_complete", "session": out, "report": out.get("report")}

    def verify_trajectory_collision(
        self,
        *,
        source: str = "timed",
        check_segments: bool = True,
        stride: int = 1,
        max_samples: int = 0,
        use_path: bool = False,
        store: bool = True,
        attach_to_traj: bool = True,
        triggered_by: str = "manual",
    ) -> dict[str, Any]:
        """
        Collision-check a clear layer of the path→trajectory pipeline.

        Layers (same joint polyline, different sample sets):
          path      — sparse planner waypoints (edges already checked at plan time)
          densified — densify_path(path, densify_step) geometric points
          timed     — TimedTrajectory.samples used for playback (default)

        Default auto/manual: source=timed, check_segments=True so we validate
        playback samples and the short edges between consecutive samples.
        """
        from arm_planner.trajectory.generate import densify_path

        with self._lock:
            robot = self.robot
            scene = self.scene
            traj = self.last_trajectory
            plan = self.last_result
            traj_defaults = self.traj_defaults
            plan_defaults = self.defaults
        if robot is None:
            raise ServiceError("model_not_loaded", "未加载机械臂模型", 400)

        src = str(source or "timed").strip().lower()
        if use_path and src in {"timed", "trajectory", ""}:
            src = "path"
        if src in {"trajectory", "samples", "timed_samples"}:
            src = "timed"
        if src not in {"timed", "densified", "path"}:
            raise ServiceError(
                "validation_error",
                "source 须为 timed | densified | path",
                400,
            )

        qs: list[list[float]] = []
        times: list[Optional[float]] = []
        why = ""
        if src == "path":
            if plan is None or not plan.path:
                raise ServiceError("not_found", "尚无规划路径可复查", 404)
            qs = [list(wp.q) for wp in plan.path]
            times = [None] * len(qs)
            why = "规划稀疏路点（规划阶段边检已覆盖；此处仅复检路点状态）"
        elif src == "densified":
            if plan is None or not plan.path:
                raise ServiceError("not_found", "尚无规划路径可加密复查", 404)
            wps = [list(wp.q) for wp in plan.path]
            step = float(getattr(traj_defaults, "densify_step", 0.12) or 0.12)
            dens = densify_path(wps, step)
            qs = [row.tolist() for row in dens]
            times = [None] * len(qs)
            why = f"路径加密折线 densify_step={step}（L∞）；与规划边检采样集合可能不同"
        else:
            if traj is None or not traj.samples:
                raise ServiceError("not_found", "尚无时间轨迹采样可复查", 404)
            qs = [list(s.q) for s in traj.samples]
            times = [float(s.t) for s in traj.samples]
            why = (
                "时间轨迹播放采样 q(t)：仍在规划折线上，但采样点集合"
                "由 densify_step + dt 决定，与规划 collision_resolution 采样不必相同"
            )

        if not qs:
            raise ServiceError("validation_error", "无可复查采样", 400)

        stride = max(1, int(stride))
        idxs = list(range(0, len(qs), stride))
        if max_samples and max_samples > 0 and len(idxs) > max_samples:
            pick = np.linspace(0, len(idxs) - 1, int(max_samples)).astype(int)
            idxs = [idxs[i] for i in pick]

        checker = CollisionChecker(robot, scene)
        reso = float(getattr(plan_defaults, "collision_resolution", 0.08) or 0.08)
        collisions: list[dict[str, Any]] = []

        def _enrich(reason: str | None, base: dict[str, Any]) -> dict[str, Any]:
            import re

            item = dict(base)
            item["reason"] = reason or "collision"
            item["obstacle_id"] = None
            item["link_name"] = None
            item["hit_type"] = "unknown"
            text = str(reason or "")
            m_obs = re.search(r"障碍「([^」]+)」", text)
            if m_obs:
                item["obstacle_id"] = m_obs.group(1)
            m_link = re.search(r"连杆「([^」]+)」", text)
            if m_link:
                item["link_name"] = m_link.group(1)
            if "自碰" in text:
                item["hit_type"] = "self"
                m_self = re.search(r"自碰：\s*(\S+)\s*<->\s*(\S+)", text)
                if m_self:
                    item["link_name"] = m_self.group(1)
                    item["link_name_b"] = m_self.group(2)
            elif "工具" in text:
                item["hit_type"] = "tool"
            elif "关节超限" in text:
                item["hit_type"] = "joint_limit"
            elif "连杆" in text or "与障碍" in text:
                item["hit_type"] = "link"
            elif "邻接段" in text:
                item["hit_type"] = "segment"
            label_parts = []
            if item.get("kind") == "segment":
                label_parts.append(
                    f"段#{item.get('index')}→#{item.get('index_b')}"
                )
            else:
                label_parts.append(f"点#{item.get('index')}")
            if item.get("t") is not None:
                label_parts.append(f"t={float(item['t']):.3f}s")
            if item.get("obstacle_id"):
                label_parts.append(f"障碍 {item['obstacle_id']}")
            if item.get("link_name"):
                label_parts.append(f"连杆 {item['link_name']}")
            if item.get("hit_type") == "tool":
                label_parts.append(
                    "工具网格" if "工具网格" in text else "工具包络"
                )
            if item.get("hit_type") == "self":
                label_parts.append("自碰")
            item["label"] = " · ".join(label_parts) if label_parts else item["reason"]
            return item

        for i in idxs:
            q = qs[i]
            reason = checker.invalid_reason(np.asarray(q, dtype=float))
            if reason is not None:
                base: dict[str, Any] = {
                    "kind": "point",
                    "index": int(i),
                    "q": q,
                }
                if times[i] is not None:
                    base["t"] = float(times[i])
                collisions.append(_enrich(reason, base))

        segments_checked = 0
        if check_segments and len(qs) >= 2:
            # Adjacent samples in the chosen layer (full sequence, not strided),
            # so gaps between playback frames cannot hide a collision.
            for i in range(len(qs) - 1):
                a = np.asarray(qs[i], dtype=float)
                b = np.asarray(qs[i + 1], dtype=float)
                segments_checked += 1
                if not checker.is_segment_valid(a, b, reso):
                    # Probe midpoint for a concrete reason (obstacle / tool / self).
                    mid = 0.5 * (a + b)
                    mid_reason = checker.invalid_reason(mid)
                    if mid_reason is None:
                        # walk a few samples on the segment for a reason string
                        mid_reason = f"邻接段碰撞（resolution={reso}）"
                        for frac in (0.25, 0.75, 0.125, 0.375, 0.625, 0.875):
                            r = checker.invalid_reason((1.0 - frac) * a + frac * b)
                            if r is not None:
                                mid_reason = r
                                mid = (1.0 - frac) * a + frac * b
                                break
                    collisions.append(
                        _enrich(
                            mid_reason,
                            {
                                "kind": "segment",
                                "index": int(i),
                                "index_b": int(i + 1),
                                "q": qs[i],
                                "q_b": qs[i + 1],
                                "q_hit": mid.tolist(),
                                "t": float(times[i]) if times[i] is not None else None,
                                "t_b": float(times[i + 1]) if times[i + 1] is not None else None,
                            },
                        )
                    )

        max_report = 32
        report = collisions[:max_report]
        out: dict[str, Any] = {
            "ok": len(collisions) == 0,
            "triggered_by": triggered_by,
            "auto": triggered_by == "auto",
            "source": src,
            "why": why,
            "check_segments": bool(check_segments),
            "segment_resolution": reso if check_segments else None,
            "collision_mode": scene.collision_mode,
            "check_self_collision": bool(getattr(scene, "check_self_collision", False)),
            "points_checked": len(idxs),
            "segments_checked": segments_checked,
            "checked": len(idxs) + segments_checked,
            "total": len(qs),
            "stride": stride,
            "collisions": report,
            "collision_count": len(collisions),
            "collisions_truncated": len(collisions) > max_report,
            "trajectory_collision_ok": len(collisions) == 0,
        }
        # Persist whenever we verified the playback layer (or densified/path for inspection).
        if store:
            with self._lock:
                self.last_trajectory_verify = out
                if attach_to_traj and self.last_trajectory is not None:
                    self.last_trajectory.collision_verify = out
        return out

    def _fk_frame(
        self,
        robot: Any,
        q: list[float] | np.ndarray,
        *,
        t: Optional[float] = None,
        qd: Optional[list[float]] = None,
        qdd: Optional[list[float]] = None,
    ) -> dict[str, Any]:
        q_a = np.asarray(q, dtype=float).reshape(-1)
        link_ts = robot.fk(q_a)
        links = [[float(t_[0, 3]), float(t_[1, 3]), float(t_[2, 3])] for t_ in link_ts]
        tool_spheres = []
        tool_viz = None
        if hasattr(robot, "tool_spheres"):
            tool_spheres = [
                {"xyz": c.tolist(), "radius": float(r)}
                for c, r in robot.tool_spheres(q_a)
            ]
        if hasattr(robot, "tool_viz"):
            tool_viz = robot.tool_viz(q_a)
        frame: dict[str, Any] = {
            "q": q_a.tolist(),
            "links": links,
            "ee": links[-1],
            "tool_spheres": tool_spheres,
            "tool_viz": tool_viz,
        }
        if t is not None:
            frame["t"] = float(t)
        if qd is not None:
            frame["qd"] = [float(x) for x in qd]
        if qdd is not None:
            frame["qdd"] = [float(x) for x in qdd]
        return frame

    def trajectory_fk(self, result: Optional[PlanResult] = None) -> dict[str, Any]:
        """FK frames for geometric path waypoints (how the plan goes)."""
        with self._lock:
            robot = self.robot
            plan = result or self.last_result
        if robot is None:
            raise ServiceError("model_not_loaded", "未加载机械臂模型", 400)
        if plan is None or not plan.path:
            raise ServiceError("not_found", "尚无路径可导出 FK", 404)

        frames = [self._fk_frame(robot, wp.q) for wp in plan.path]
        out = {
            "job_id": plan.job_id,
            "algorithm": plan.algorithm,
            "success": plan.success,
            "kind": "path",
            "frames": frames,
            "obstacles": self._scene_obstacles(),
            "tool": self.get_tool(),
            "tree": plan.tree.to_dict() if plan.tree else None,
        }
        out.update(self._viz_meta())
        return out

    def timed_trajectory_fk(self) -> dict[str, Any]:
        """FK frames for timed trajectory samples (real motion state)."""
        with self._lock:
            robot = self.robot
            traj = self.last_trajectory
            plan = self.last_result
        if robot is None:
            raise ServiceError("model_not_loaded", "未加载机械臂模型", 400)
        if traj is None or not traj.samples:
            raise ServiceError("not_found", "尚无时间轨迹可导出 FK", 404)

        frames = [
            self._fk_frame(robot, s.q, t=s.t, qd=s.qd, qdd=s.qdd) for s in traj.samples
        ]
        out = {
            "job_id": traj.job_id,
            "algorithm": plan.algorithm if plan else "",
            "success": True,
            "kind": "trajectory",
            "duration": float(traj.duration),
            "dt": float(traj.dt),
            "method": traj.method,
            "frames": frames,
            "obstacles": self._scene_obstacles(),
            "tool": self.get_tool(),
        }
        out.update(self._viz_meta())
        return out

    def workspace_viz(self) -> dict[str, Any]:
        """
        Combined canvas payload:
        - path_frames: geometric waypoints (route preview)
        - traj_frames: timed samples (executable motion)
        Playback should follow traj_frames when present.

        G11 excitation may publish ``last_trajectory`` without a plan path;
        in that case path_frames are a downsampled view of the timed samples.
        """
        with self._lock:
            robot = self.robot
            plan = self.last_result
            traj = self.last_trajectory
        if robot is None:
            raise ServiceError("model_not_loaded", "未加载机械臂模型", 400)
        has_plan_path = bool(plan is not None and getattr(plan, "path", None))
        has_traj = bool(traj is not None and getattr(traj, "samples", None))
        if not has_plan_path and not has_traj:
            raise ServiceError("not_found", "尚无规划路径或时间轨迹", 404)

        # Path polyline: show whenever we have geometric waypoints (even if timed
        # traj failed collision). Timed traj only when collision-free + success.
        path_frames: list[dict[str, Any]] = []
        if has_plan_path:
            path_frames = [self._fk_frame(robot, wp.q) for wp in plan.path]  # type: ignore[union-attr]
        traj_frames: list[dict[str, Any]] = []
        traj_meta: dict[str, Any] = {}
        with self._lock:
            stored_cv = self.last_trajectory_verify
        cv = traj.collision_verify if traj is not None else stored_cv
        traj_ok = has_traj and (cv is None or cv.get("ok") is not False)
        plan_ok = (not has_plan_path) or bool(getattr(plan, "success", False))
        if traj_ok and plan_ok:
            traj_frames = [
                self._fk_frame(robot, s.q, t=s.t, qd=s.qd, qdd=s.qdd)
                for s in traj.samples  # type: ignore[union-attr]
            ]
            traj_meta = {
                "duration": float(traj.duration),  # type: ignore[union-attr]
                "dt": float(traj.dt),  # type: ignore[union-attr]
                "method": traj.method,  # type: ignore[union-attr]
                "n_samples": int(traj.n_samples),  # type: ignore[union-attr]
            }
            if traj.collision_verify is not None:  # type: ignore[union-attr]
                cv = traj.collision_verify  # type: ignore[union-attr]
                traj_meta["collision_verify"] = {
                    "ok": bool(cv.get("ok")),
                    "source": cv.get("source"),
                    "points_checked": cv.get("points_checked"),
                    "segments_checked": cv.get("segments_checked"),
                    "collision_count": cv.get("collision_count"),
                    "triggered_by": cv.get("triggered_by"),
                    "auto": bool(cv.get("auto")),
                }
        elif isinstance(cv, dict) and cv.get("ok") is False:
            # Expose failed timed-verify for the collision list UI; no traj paint.
            traj_meta["collision_verify"] = {
                "ok": False,
                "source": cv.get("source"),
                "points_checked": cv.get("points_checked"),
                "segments_checked": cv.get("segments_checked"),
                "collision_count": cv.get("collision_count"),
                "collisions": cv.get("collisions") or [],
                "triggered_by": cv.get("triggered_by"),
                "auto": bool(cv.get("auto")),
            }

        # Excitation-only: no RRT path — paint a thinned polyline from traj samples.
        if not path_frames and traj_frames:
            n = len(traj_frames)
            stride = max(1, n // 40) if n > 40 else 1
            path_frames = [
                traj_frames[i]
                for i in range(0, n, stride)
                if i < n
            ]
            if path_frames and path_frames[-1] is not traj_frames[-1]:
                path_frames.append(traj_frames[-1])

        job_id = (
            getattr(plan, "job_id", None)
            if plan is not None
            else getattr(traj, "job_id", None) if traj is not None else None
        )
        algorithm = (
            getattr(plan, "algorithm", None)
            if plan is not None
            else getattr(traj, "method", None) if traj is not None else None
        )
        success = bool(plan.success) if plan is not None else bool(traj_frames)

        out: dict[str, Any] = {
            "job_id": job_id,
            "algorithm": algorithm,
            "success": success,
            "path_frames": path_frames,
            "traj_frames": traj_frames,
            "trajectory": traj_meta,
            # Prefer timed frames when safe; else geometric path for inspection.
            "frames": traj_frames if traj_frames else path_frames,
            "obstacles": self._scene_obstacles(),
            "tool": self.get_tool(),
            "tree": plan.tree.to_dict() if plan is not None and plan.tree else None,
            "collision_verify": traj_meta.get("collision_verify"),
            "source": "trajectory" if (traj_frames and not has_plan_path) else "plan",
        }
        out.update(self._viz_meta())
        return out

    def record_playback_video(
        self,
        *,
        source: str = "trajectory",
        speed: float = 1.0,
        fps: float = 24.0,
        width: int = 1280,
        height: int = 720,
        cameras: Optional[list[Any]] = None,
        layout: str = "grid",
        show_path: bool = True,
        show_traj: bool = True,
        max_duration_s: float = 60.0,
        job_id: Optional[str] = None,
        base_url: Optional[str] = None,
        prefer_canvas: bool = True,
    ) -> dict[str, Any]:
        """Render multi-camera MP4 of last path/trajectory; returns export meta + path.

        Prefer capturing the real Three.js canvas (same as GUI) via PyQt WebEngine;
        fall back to pyvista STL offline render when canvas capture is unavailable.
        """
        from arm_planner.paths import ensure_user_dirs
        from arm_planner.viz.video_export import export_playback_video

        viz = self.workspace_viz()
        if job_id and job_id != viz.get("job_id"):
            raise ServiceError("not_found", "job_id 不匹配最近结果", 404)

        src = "path" if str(source).lower() == "path" else "trajectory"
        path_frames = list(viz.get("path_frames") or [])
        traj_frames = list(viz.get("traj_frames") or [])
        if src == "trajectory" and traj_frames:
            frames = traj_frames
        elif path_frames:
            frames = path_frames
        else:
            frames = traj_frames
        if not frames:
            raise ServiceError("not_found", "无可录像的路径/轨迹帧", 404)

        jid = str(viz.get("job_id") or "video")
        exports = ensure_user_dirs()["exports"]
        out_mp4 = Path(exports) / f"{jid}_playback.mp4"

        canvas_err: Optional[str] = None
        if prefer_canvas and base_url:
            from arm_planner.viz.canvas_capture import try_capture_canvas_video

            # One silent retry — WebEngine capture can flake once under load.
            for attempt in range(2):
                try:
                    meta = try_capture_canvas_video(
                        base_url=base_url,
                        out_path=out_mp4,
                        source=src,
                        speed=speed,
                        fps=fps,
                        width=width,
                        height=height,
                        cameras=cameras,
                        layout=layout,
                        show_path=show_path,
                        show_traj=show_traj,
                        max_duration_s=max_duration_s,
                        job_id=jid,
                    )
                    if meta is not None:
                        meta["ok"] = True
                        meta["job_id"] = jid
                        meta["source"] = src
                        meta["cameras"] = [
                            c
                            if isinstance(c, str)
                            else str((c or {}).get("id") or "cam")
                            for c in (cameras or ["iso"])
                        ][:4]
                        meta["layout"] = layout
                        meta["speed"] = float(speed)
                        if attempt > 0:
                            meta["canvas_retry"] = attempt
                        return meta
                    canvas_err = "canvas capture returned no meta"
                except Exception as exc:  # noqa: BLE001
                    canvas_err = str(exc)
                if attempt == 0:
                    continue

        with self._lock:
            robot = self.robot
        if robot is None:
            raise ServiceError("model_not_loaded", "未加载机械臂模型", 400)
        try:
            meta = export_playback_video(
                robot=robot,
                frames=frames,
                obstacles=list(viz.get("obstacles") or []),
                path_frames=path_frames,
                traj_frames=traj_frames,
                source=src,
                speed=speed,
                fps=fps,
                width=width,
                height=height,
                cameras=cameras,
                layout=layout,
                show_path=show_path,
                show_traj=show_traj,
                max_duration_s=max_duration_s,
                job_id=jid,
                out_path=out_mp4,
            )
        except ValueError as exc:
            raise ServiceError("bad_request", str(exc), 400) from exc
        except RuntimeError as exc:
            raise ServiceError("export_failed", str(exc), 500) from exc
        meta["ok"] = True
        if canvas_err:
            meta["canvas_fallback_reason"] = canvas_err[:500]
        return meta