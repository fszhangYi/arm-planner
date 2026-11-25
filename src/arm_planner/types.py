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

    def to_dict(self) -> dict[str, Any]:
        return {
            "frame": self.frame,
            "collision_mode": self.collision_mode,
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

    def to_dict(self) -> dict[str, Any]:
        return {
            "enabled": bool(self.enabled),
            "type": self.type,
            "pose": self.pose.to_dict(),
            "radius": self.radius,
            "size": list(self.size) if self.size is not None else None,
            "name": self.name,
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