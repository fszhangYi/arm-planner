from __future__ import annotations

import threading
import uuid
from pathlib import Path
from typing import Any, Optional

import numpy as np
import yaml

from arm_planner.planners.registry import get_planner, list_algorithms, register_defaults
from arm_planner.robot.dh import DHRobot, load_robot_yaml
from arm_planner.scene.collision import CollisionChecker
from arm_planner.scene.obstacles import load_scene_yaml, scene_from_dict
from arm_planner.types import (
    CompareResult,
    JointState,
    PlanParams,
    PlanResult,
    SceneState,
)


class ServiceError(Exception):
    def __init__(self, code: str, message: str, http_status: int = 400) -> None:
        super().__init__(message)
        self.code = code
        self.message = message
        self.http_status = http_status


class PlanningService:
    def __init__(self) -> None:
        register_defaults()
        self.robot: Optional[DHRobot] = None
        self.scene: SceneState = SceneState()
        self.defaults = PlanParams()
        self.last_result: Optional[PlanResult] = None
        self.last_compare: Optional[CompareResult] = None
        self._lock = threading.RLock()
        self.cancel_flag = threading.Event()
        self.planning = False

    def load_robot(self, path: str | Path) -> dict[str, Any]:
        robot = load_robot_yaml(path)
        with self._lock:
            self.robot = robot
        return robot.summary().to_dict()

    def load_scene(self, path: str | Path) -> dict[str, Any]:
        scene = load_scene_yaml(path)
        with self._lock:
            self.scene = scene
        return scene.to_dict()

    def set_scene(self, data: dict[str, Any]) -> dict[str, Any]:
        scene = scene_from_dict(data)
        with self._lock:
            self.scene = scene
        return scene.to_dict()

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
        robot_path = case_dir / "robot.yaml"
        scene_path = case_dir / "scene.yaml"
        plan_path = case_dir / "plan_defaults.yaml"
        # also accept examples layout filenames via explicit helpers
        if robot_path.exists():
            out["robot"] = self.load_robot(robot_path)
        if scene_path.exists():
            out["scene"] = self.load_scene(scene_path)
        if plan_path.exists():
            out["defaults"] = self.load_plan_defaults(plan_path)
        return out

    def load_examples_bundle(
        self,
        robot_yaml: str | Path,
        scene_yaml: str | Path,
        plan_yaml: str | Path,
    ) -> dict[str, Any]:
        return {
            "robot": self.load_robot(robot_yaml),
            "scene": self.load_scene(scene_yaml),
            "defaults": self.load_plan_defaults(plan_yaml),
        }

    def algorithms(self) -> list[str]:
        return list_algorithms()

    def request_cancel(self) -> None:
        self.cancel_flag.set()

    def run_plan(
        self,
        start: list[float],
        goal: list[float],
        params_override: Optional[dict[str, Any]] = None,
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

            checker = CollisionChecker(robot, scene)
            result = planner.plan(  # type: ignore[attr-defined]
                start_a,
                goal_a,
                robot,
                checker,
                params,
                cancel=self.cancel_flag.is_set,
            )
            with self._lock:
                self.last_result = result
            return result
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
                    "path_length": r.metrics.path_length,
                    "time_ms": r.metrics.time_ms,
                    "success": r.success,
                }
                for r in runs
            ],
            key=lambda x: (not x["success"], x["path_length"], x["time_ms"]),
        )
        result = CompareResult(compare_id=str(uuid.uuid4()), runs=runs, ranking=ranking)
        with self._lock:
            self.last_compare = result
        return result

    def health(self) -> dict[str, Any]:
        return {
            "ok": True,
            "app": "arm-planner",
            "version": "0.1.0",
            "planning": self.planning,
            "model_loaded": self.robot is not None,
        }

    def _scene_obstacles(self) -> list[dict[str, Any]]:
        obstacles = []
        for obs in self.scene.obstacles:
            if not obs.enabled:
                continue
            obstacles.append(
                {
                    "id": obs.id,
                    "type": obs.type,
                    "xyz": list(obs.pose.xyz),
                    "rpy": list(obs.pose.rpy),
                    "radius": obs.radius,
                    "size": list(obs.size) if obs.size else None,
                }
            )
        return obstacles

    def _viz_meta(self) -> dict[str, Any]:
        name = getattr(self.robot, "name", "") if self.robot else ""
        urdf = None
        joint_names = []
        if self.robot is not None:
            joint_names = list(getattr(self.robot, "joint_names", []) or [])
            # Elite CS66 meshes come from sensors-arm static models mount.
            if "cs66" in str(name).lower() or str(name) == "elite_cs66":
                urdf = "/models/cs66/cs66.urdf"
        return {"robot_name": name, "urdf": urdf, "joint_names": joint_names}

    def preview_fk(self, q: list[float]) -> dict[str, Any]:
        with self._lock:
            robot = self.robot
        if robot is None:
            raise ServiceError("model_not_loaded", "未加载机械臂模型", 400)
        q_a = np.asarray(q, dtype=float).reshape(-1)
        if q_a.size != robot.dof:
            raise ServiceError("validation_error", f"q 维度必须为 {robot.dof}", 400)
        link_ts = robot.fk(q_a)
        links = [[float(t[0, 3]), float(t[1, 3]), float(t[2, 3])] for t in link_ts]
        frame = {"q": q_a.tolist(), "links": links, "ee": links[-1]}
        out = {
            "frames": [frame],
            "obstacles": self._scene_obstacles(),
            "tree": None,
            "success": True,
            "algorithm": "preview",
        }
        out.update(self._viz_meta())
        return out

    def trajectory_fk(self, result: Optional[PlanResult] = None) -> dict[str, Any]:
        """Link polyline samples for each waypoint (for Three.js workspace view)."""
        with self._lock:
            robot = self.robot
            plan = result or self.last_result
        if robot is None:
            raise ServiceError("model_not_loaded", "未加载机械臂模型", 400)
        if plan is None or not plan.path:
            raise ServiceError("not_found", "尚无路径可导出 FK", 404)

        frames: list[dict[str, Any]] = []
        for wp in plan.path:
            q = np.asarray(wp.q, dtype=float)
            link_ts = robot.fk(q)
            links = [[float(t[0, 3]), float(t[1, 3]), float(t[2, 3])] for t in link_ts]
            ee = links[-1]
            frames.append({"q": list(wp.q), "links": links, "ee": ee})

        out = {
            "job_id": plan.job_id,
            "algorithm": plan.algorithm,
            "success": plan.success,
            "frames": frames,
            "obstacles": self._scene_obstacles(),
            "tree": plan.tree.to_dict() if plan.tree else None,
        }
        out.update(self._viz_meta())
        return out