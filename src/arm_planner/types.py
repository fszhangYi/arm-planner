from __future__ import annotations

from dataclasses import asdict, dataclass, field
from datetime import datetime, timezone
from typing import Any, Literal, Optional


Space = Literal["joint", "cartesian"]
ObstacleType = Literal["sphere", "aabb", "mesh"]
CollisionMode = Literal["sphere_approx", "aabb", "mesh"]
RobotSource = Literal["dh", "urdf"]


def utc_now_iso() -> str:
    return datetime.now(timezone.utc).isoformat()


@dataclass
class Pose:
    xyz: list[float]
    rpy: list[float] = field(default_factory=lambda: [0.0, 0.0, 0.0])

    def to_dict(self) -> dict[str, Any]:
        return {"xyz": list(self.xyz), "rpy": list(self.rpy)}


@dataclass
class JointState:
    q: list[float]

    def to_dict(self) -> dict[str, Any]:
        return {"q": list(self.q)}


@dataclass
class Obstacle:
    id: str
    type: ObstacleType
    pose: Pose
    radius: Optional[float] = None
    size: Optional[list[float]] = None
    mesh_path: Optional[str] = None
    enabled: bool = True

    def to_dict(self) -> dict[str, Any]:
        return {
            "id": self.id,
            "type": self.type,
            "pose": self.pose.to_dict(),
            "radius": self.radius,
            "size": list(self.size) if self.size is not None else None,
            "mesh_path": self.mesh_path,
            "enabled": self.enabled,
        }


@dataclass
class SceneState:
    frame: str = "world"
    obstacles: list[Obstacle] = field(default_factory=list)
    collision_mode: CollisionMode = "sphere_approx"
    check_self_collision: bool = False

    def to_dict(self) -> dict[str, Any]:
        return {
            "frame": self.frame,
            "collision_mode": self.collision_mode,
            "check_self_collision": bool(self.check_self_collision),
            "obstacles": [o.to_dict() for o in self.obstacles],
        }


@dataclass
class ToolCollision:
    """Optional end-effector / tool collision geometry in flange (EE) frame."""

    enabled: bool = False
    type: ObstacleType = "sphere"
    pose: Pose = field(default_factory=lambda: Pose(xyz=[0.0, 0.0, 0.08], rpy=[0.0, 0.0, 0.0]))
    radius: Optional[float] = 0.05
    size: Optional[list[float]] = None
    name: str = "tool"
    # When True and meshes load: FCL/GJK tool mesh vs obstacles; else OBB envelope.
    use_mesh: bool = False
    mesh_paths: Optional[list[str]] = None
    mesh_unit: str = "m"

    def to_dict(self) -> dict[str, Any]:
        return {
            "enabled": bool(self.enabled),
            "type": self.type,
            "pose": self.pose.to_dict(),
            "radius": self.radius,
            "size": list(self.size) if self.size is not None else None,
            "name": self.name,
            "use_mesh": bool(self.use_mesh),
            "mesh_paths": list(self.mesh_paths) if self.mesh_paths else None,
            "mesh_unit": self.mesh_unit,
        }


@dataclass
class RobotSummary:
    name: str
    dof: int
    joint_names: list[str]
    q_min: list[float]
    q_max: list[float]
    source: RobotSource
    has_collision_geometry: bool
    warnings: list[str] = field(default_factory=list)
    tool: Optional[dict[str, Any]] = None

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


@dataclass
class PlanParams:
    algorithm: str = "bi_rrt"
    space: Space = "joint"
    seed: Optional[int] = 42
    max_iterations: int = 5000
    goal_tolerance: float = 0.12
    step_size: float = 0.15
    collision_resolution: float = 0.08
    timeout_s: float = 30.0
    return_tree: bool = False
    tree_max_nodes: int = 2000
    strict_params: bool = False
    extra: dict[str, Any] = field(default_factory=dict)

    def merged(self, override: Optional[dict[str, Any]]) -> "PlanParams":
        if not override:
            return PlanParams(**asdict(self))
        data = asdict(self)
        extra = dict(data.get("extra") or {})
        for key, value in override.items():
            if key == "extra" and isinstance(value, dict):
                extra.update(value)
            elif key in data:
                data[key] = value
        data["extra"] = extra
        return PlanParams(**data)

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


@dataclass
class PathMetrics:
    path_length: float = 0.0
    n_waypoints: int = 0
    n_nodes: int = 0
    n_iterations: int = 0
    time_ms: float = 0.0
    success: bool = False
    message: str = ""

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


@dataclass
class TreeNode:
    id: int
    q: list[float]
    parent: Optional[int]

    def to_dict(self) -> dict[str, Any]:
        return {"id": self.id, "q": list(self.q), "parent": self.parent}


@dataclass
class TreeSummary:
    nodes: list[TreeNode]
    truncated: bool
    total_nodes: int

    def to_dict(self) -> dict[str, Any]:
        return {
            "nodes": [n.to_dict() for n in self.nodes],
            "truncated": self.truncated,
            "total_nodes": self.total_nodes,
        }


@dataclass
class PlanResult:
    job_id: str
    algorithm: str
    success: bool
    space: str
    seed_used: int
    start: JointState
    goal: JointState
    path: list[JointState]
    metrics: PathMetrics
    tree: Optional[TreeSummary] = None
    created_at: str = field(default_factory=utc_now_iso)
    robot_name: str = ""
    warnings: list[str] = field(default_factory=list)

    def to_dict(self) -> dict[str, Any]:
        return {
            "job_id": self.job_id,
            "algorithm": self.algorithm,
            "success": self.success,
            "space": self.space,
            "seed_used": self.seed_used,
            "start": self.start.to_dict(),
            "goal": self.goal.to_dict(),
            "path": [p.to_dict() for p in self.path],
            "metrics": self.metrics.to_dict(),
            "tree": self.tree.to_dict() if self.tree else None,
            "created_at": self.created_at,
            "robot_name": self.robot_name,
            "warnings": list(self.warnings),
        }


@dataclass
class CompareResult:
    compare_id: str
    runs: list[PlanResult]
    ranking: list[dict[str, Any]]

    def to_dict(self) -> dict[str, Any]:
        return {
            "compare_id": self.compare_id,
            "runs": [r.to_dict() for r in self.runs],
            "ranking": list(self.ranking),
        }


@dataclass
class TrajectoryParams:
    """Joint-space time parameterization (trapezoid / optional S-curve)."""

    # Lab-safe defaults (rad). a_max=2 (~115°/s²) feels like a bang on EC616.
    v_max: float | list[float] = 0.4
    a_max: float | list[float] = 0.5
    j_max: float = 5.0
    speed_scale: float = 0.6
    dt: float = 0.02
    densify_step: float = 0.12
    continuity: str = "coast"
    method: str = "scurve"

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)

    def merged(self, override: Optional[dict[str, Any]]) -> "TrajectoryParams":
        if not override:
            return TrajectoryParams(**asdict(self))
        data = asdict(self)
        for key, value in override.items():
            if key in data and value is not None:
                data[key] = value
        return TrajectoryParams(**data)


@dataclass
class TrajectorySample:
    t: float
    q: list[float]
    qd: list[float]
    qdd: list[float]

    def to_dict(self) -> dict[str, Any]:
        return {
            "t": float(self.t),
            "q": list(self.q),
            "qd": list(self.qd),
            "qdd": list(self.qdd),
        }


@dataclass
class TimedTrajectory:
    job_id: str
    method: str
    dt: float
    duration: float
    n_samples: int
    v_max: list[float]
    a_max: list[float]
    path_waypoints: int
    densified_waypoints: int
    samples: list[TrajectorySample]
    created_at: str = field(default_factory=utc_now_iso)
    warnings: list[str] = field(default_factory=list)
    speed_scale: float = 1.0
    j_max: float = 0.0
    continuity: str = "coast"
    # Collision recheck after densify/timing (path samples ≠ traj samples).
    collision_verify: Optional[dict[str, Any]] = None
    # R3: vel/acc/jerk (+ optional TT) executability report.
    executability: Optional[dict[str, Any]] = None

    def to_dict(self, include_samples: bool = True) -> dict[str, Any]:
        out: dict[str, Any] = {
            "job_id": self.job_id,
            "method": self.method,
            "dt": float(self.dt),
            "duration": float(self.duration),
            "n_samples": int(self.n_samples),
            "v_max": list(self.v_max),
            "a_max": list(self.a_max),
            "j_max": float(self.j_max),
            "speed_scale": float(self.speed_scale),
            "continuity": self.continuity,
            "path_waypoints": int(self.path_waypoints),
            "densified_waypoints": int(self.densified_waypoints),
            "created_at": self.created_at,
            "warnings": list(self.warnings),
        }
        if self.collision_verify is not None:
            out["collision_verify"] = dict(self.collision_verify)
        if self.executability is not None:
            out["executability"] = dict(self.executability)
        if include_samples:
            out["samples"] = [s.to_dict() for s in self.samples]
        return out