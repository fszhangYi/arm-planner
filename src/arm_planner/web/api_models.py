"""Pydantic request bodies for the public HTTP API (OpenAPI / Swagger)."""
from __future__ import annotations

from typing import Any, Optional

from pydantic import BaseModel, Field


class PlanParamsBody(BaseModel):
    algorithm: Optional[str] = Field(None, description="规划算法，如 bi_rrt / rrt / rrt_star")
    space: Optional[str] = Field(None, description="规划空间，当前仅 joint")
    seed: Optional[int] = Field(None, description="随机种子")
    max_iterations: Optional[int] = Field(None, ge=1)
    goal_tolerance: Optional[float] = Field(None, gt=0)
    step_size: Optional[float] = Field(None, gt=0)
    collision_resolution: Optional[float] = Field(None, gt=0)
    timeout_s: Optional[float] = Field(None, gt=0)
    return_tree: Optional[bool] = None
    tree_max_nodes: Optional[int] = None
    strict_params: Optional[bool] = None
    extra: Optional[dict[str, Any]] = Field(None, description="算法专属参数，如 goal_bias")


class PlanRunBody(BaseModel):
    start: list[float] = Field(..., description="起点关节角 (rad)，长度=DOF")
    goal: list[float] = Field(..., description="终点关节角 (rad)，长度=DOF")
    params: Optional[PlanParamsBody] = Field(None, description="覆盖默认规划参数")


class CompareBody(BaseModel):
    algorithms: list[str] = Field(..., description="要对比的算法名列表")
    start: list[float]
    goal: list[float]
    params: Optional[PlanParamsBody] = None


class PathBody(BaseModel):
    path: str = Field(..., description="本地 YAML/配置文件绝对或相对路径")


class ProfileBody(BaseModel):
    id: str = Field(..., description="构型 id：demo_6r | elite_cs66")


class ObstacleBody(BaseModel):
    id: str
    type: str = Field("aabb", description="aabb | sphere | mesh")
    pose: dict[str, Any] = Field(default_factory=lambda: {"xyz": [0, 0, 0], "rpy": [0, 0, 0]})
    size: Optional[list[float]] = None
    radius: Optional[float] = None
    enabled: bool = True


class SceneBody(BaseModel):
    frame: str = "world"
    collision_mode: str = Field("sphere_approx", description="碰撞模式标记")
    obstacles: list[ObstacleBody] = Field(default_factory=list)


class LoginBody(BaseModel):
    username: str
    password: str


class ExportBody(BaseModel):
    job_id: Optional[str] = Field(None, description="可选，须与最近一次规划 job_id 一致")
    views: list[str] = Field(
        default_factory=lambda: ["workspace", "joints", "tree"],
        description="导出视图",
    )


class PreviewBody(BaseModel):
    q: list[float] = Field(..., description="关节角 (rad)")


class PoseBody(BaseModel):
    xyz: list[float] = Field(..., min_length=3, max_length=3, description="末端位置 m")
    rpy: list[float] = Field(..., min_length=3, max_length=3, description="末端姿态 rad，RPY")
    seed_q: Optional[list[float]] = Field(None, description="IK 初值关节角")


class ToolBody(BaseModel):
    enabled: bool = False
    name: str = "tool"
    type: str = Field("aabb", description="aabb | sphere | mesh")
    pose: dict[str, Any] = Field(
        default_factory=lambda: {"xyz": [0.0, 0.0, 0.08], "rpy": [0.0, 0.0, 0.0]},
        description="相对法兰系位姿",
    )
    radius: Optional[float] = Field(0.05, description="sphere 模式半径，或 aabb 参考对角")
    size: Optional[list[float]] = Field(
        default_factory=lambda: [0.08, 0.08, 0.12],
        description="aabb 包络尺寸 [sx,sy,sz] m",
    )
