"""Pydantic request/response models for the public HTTP API (OpenAPI / Swagger)."""
from __future__ import annotations

from typing import Any, Literal, Optional

from pydantic import BaseModel, Field, model_validator


R8Action = Literal[
    "launch",
    "stop",
    "plan",
    "compare",
    "sync",
    "status",
    "pull_path",
]

JointConvertDirection = Literal["machine_to_urdf", "urdf_to_machine"]


# ---------------------------------------------------------------------------
# Plan
# ---------------------------------------------------------------------------


class PlanParamsBody(BaseModel):
    algorithm: Optional[str] = Field(
        None, description="规划算法，如 bi_rrt / rrt / rrt_star / apf_rrt"
    )
    space: Optional[str] = Field(None, description="规划空间，当前仅 joint")
    seed: Optional[int] = Field(None, description="随机种子")
    max_iterations: Optional[int] = Field(None, ge=1)
    goal_tolerance: Optional[float] = Field(None, gt=0, description="关节空间目标容差 (rad)")
    step_size: Optional[float] = Field(None, gt=0, description="RRT 扩展步长 (rad)")
    collision_resolution: Optional[float] = Field(
        None,
        gt=0,
        description="关节空间线段碰撞采样步长 (rad)；请勿为提速而故意放大",
    )
    timeout_s: Optional[float] = Field(None, gt=0)
    return_tree: Optional[bool] = None
    tree_max_nodes: Optional[int] = None
    strict_params: Optional[bool] = None
    extra: Optional[dict[str, Any]] = Field(
        None,
        description=(
            "算法专属与后处理：goal_bias / rewire_radius / shortcut_rounds；"
            "R5 path_optimize（bool|dict，默认 true）；"
            "R9 traj_optimize（bool|dict，默认 false）= CHOMP-lite；"
            "collision_replan_attempts（默认 5）= 轨迹碰撞后换种子重规划次数"
        ),
        examples=[
            {
                "goal_bias": 0.25,
                "path_optimize": True,
                "traj_optimize": False,
                "collision_replan_attempts": 5,
            }
        ],
    )

    model_config = {
        "json_schema_extra": {
            "examples": [
                {
                    "algorithm": "bi_rrt",
                    "seed": 42,
                    "max_iterations": 8000,
                    "step_size": 0.18,
                    "collision_resolution": 0.08,
                    "timeout_s": 30,
                    "extra": {"goal_bias": 0.25},
                }
            ]
        }
    }


class PlanRunBody(BaseModel):
    start: list[float] = Field(..., description="起点关节角 (rad)，长度=DOF")
    goal: list[float] = Field(..., description="终点关节角 (rad)，长度=DOF")
    params: Optional[PlanParamsBody] = Field(
        None,
        description="覆盖默认规划参数；成功后服务会自动按轨迹默认参数生成 TimedTrajectory",
    )
    store: bool = Field(
        True,
        description=(
            "是否写入 last_result / last_trajectory。"
            "R8 对照等旁路规划应传 false，避免覆盖画布本地路径。"
        ),
    )

    model_config = {
        "json_schema_extra": {
            "examples": [
                {
                    "start": [0, 0, 0, 0, 0, 0],
                    "goal": [-0.6, 0.3, 0.2, -0.2, 0.4, 0.1],
                    "params": {"algorithm": "bi_rrt", "seed": 42},
                }
            ]
        }
    }


class CompareBody(BaseModel):
    algorithms: list[str] = Field(
        ...,
        description="要对比的算法名列表",
        examples=[["rrt", "bi_rrt", "apf_rrt"]],
    )
    start: list[float]
    goal: list[float]
    params: Optional[PlanParamsBody] = Field(
        None, description="共享参数（不含 algorithm；各 run 使用 algorithms[i]）"
    )


class CompareSelectBody(BaseModel):
    algorithm: Optional[str] = Field(None, description="按算法名切换（同名取最后一次）")
    job_id: Optional[str] = Field(None, description="按 job_id 精确切换")
    index: Optional[int] = Field(None, ge=0, description="按 runs 列表下标切换（从 0 起）")


# ---------------------------------------------------------------------------
# Paths / runtime / scene / model
# ---------------------------------------------------------------------------


class PathBody(BaseModel):
    path: str = Field(..., description="本地 YAML/配置文件绝对或相对路径")


class ProfileBody(BaseModel):
    id: str = Field(
        ...,
        description="构型 id：demo_6r | elite_cs66 | elite_ec616 | 用户创建 id",
    )


class DhRowBody(BaseModel):
    alpha: float = Field(..., description="连杆扭角 rad")
    a: float = Field(..., description="连杆长度 m")
    d: float = Field(..., description="连杆偏距 m")
    theta_offset: float = Field(0.0, description="关节角零位偏置 rad")


class CreateRobotProfileBody(BaseModel):
    """创建用户机械臂构型（持久化到用户目录，可被 load-profile 加载）。"""

    id: str = Field(
        ...,
        description="构型 id（字母开头，字母数字_-，不可与内置 demo_6r/elite_cs66/elite_ec616 冲突）",
        examples=["my_6r"],
    )
    label: Optional[str] = Field(None, description="显示名；默认用 name/id")
    description: Optional[str] = Field(None, description="说明")
    name: Optional[str] = Field(None, description="robot.yaml 内 name")
    source: str = Field("dh", description="dh | mdh")
    dof: Optional[int] = Field(None, ge=1, le=16, description="自由度；默认=joint_names 长度")
    joint_names: Optional[list[str]] = Field(
        None, description="关节名列表；空则自动 j1..jn（from_path 时可省略）"
    )
    q_min: Optional[list[float]] = Field(
        None, description="关节下限 rad（手写 DH/MDH 时必填；from_path 可省略）"
    )
    q_max: Optional[list[float]] = Field(
        None, description="关节上限 rad（手写 DH/MDH 时必填；from_path 可省略）"
    )
    dh: Optional[list[DhRowBody]] = Field(
        None, description="标准 DH 参数表（与 mdh 二选一）"
    )
    mdh: Optional[dict[str, Any]] = Field(
        None,
        description="MDH：{alpha_rad,a_m,d_m,theta_offset?} 各为长度=DOF 的数组",
    )
    link_radius_approx: float = Field(0.04, gt=0, description="连杆球近似半径 m")
    mesh_unit: str = Field("m", description="m | mm")
    urdf_path: Optional[str] = Field(None, description="可选 URDF/碰撞网格路径")
    tool: Optional[dict[str, Any]] = Field(
        None, description="可选末端工具（同 PUT /api/model/tool）"
    )
    scene: Optional[dict[str, Any]] = Field(
        None, description="可选初始场景；默认空障碍物"
    )
    plan_defaults: Optional[dict[str, Any]] = Field(
        None, description="可选规划默认参数；默认复制 examples/plan_defaults.yaml"
    )
    start_q: Optional[list[float]] = Field(None, description="GUI/对比用起点")
    goal_q: Optional[list[float]] = Field(None, description="GUI/对比用终点")
    from_path: Optional[str] = Field(
        None,
        description="从已有 robot.yaml 导入（可与 id/label/name 联用；忽略 dh/q_*）",
    )
    activate: bool = Field(True, description="创建成功后立即 load-profile 激活")
    overwrite: bool = Field(False, description="覆盖已存在的同名用户构型")
    adapter: Optional[dict[str, Any]] = Field(
        None,
        description=(
            "可选：创建时一并上传执行 adapter 绑定"
            "（adapter_id 须为已注册 id，另可带 robot_ip / primary_port 等；不接受可执行代码）"
        ),
    )

    model_config = {
        "json_schema_extra": {
            "examples": [
                {
                    "id": "my_6r",
                    "label": "我的六轴",
                    "source": "dh",
                    "joint_names": ["j1", "j2", "j3", "j4", "j5", "j6"],
                    "q_min": [-3.14, -1.57, -1.57, -3.14, -1.57, -3.14],
                    "q_max": [3.14, 1.57, 1.57, 3.14, 1.57, 3.14],
                    "dh": [
                        {"alpha": 0.0, "a": 0.0, "d": 0.15, "theta_offset": 0.0},
                        {
                            "alpha": -1.57079632679,
                            "a": 0.0,
                            "d": 0.0,
                            "theta_offset": 0.0,
                        },
                        {"alpha": 0.0, "a": 0.35, "d": 0.0, "theta_offset": 0.0},
                        {
                            "alpha": -1.57079632679,
                            "a": 0.0,
                            "d": 0.30,
                            "theta_offset": 0.0,
                        },
                        {
                            "alpha": 1.57079632679,
                            "a": 0.0,
                            "d": 0.0,
                            "theta_offset": 0.0,
                        },
                        {
                            "alpha": -1.57079632679,
                            "a": 0.0,
                            "d": 0.08,
                            "theta_offset": 0.0,
                        },
                    ],
                    "activate": True,
                }
            ]
        }
    }


class ObstacleBody(BaseModel):
    id: str
    type: str = Field("aabb", description="aabb | sphere | mesh")
    pose: dict[str, Any] = Field(
        default_factory=lambda: {"xyz": [0, 0, 0], "rpy": [0, 0, 0]}
    )
    # Flat aliases (canvas/GUI often sends xyz/rpy at top level)
    xyz: Optional[list[float]] = Field(None, description="等价于 pose.xyz")
    rpy: Optional[list[float]] = Field(None, description="等价于 pose.rpy")
    size: Optional[list[float]] = Field(None, description="aabb 尺寸 [sx,sy,sz] m")
    radius: Optional[float] = Field(None, description="sphere 半径 m")
    enabled: bool = True

    @model_validator(mode="after")
    def _merge_flat_pose(self) -> "ObstacleBody":
        pose = dict(self.pose or {})
        if self.xyz is not None:
            pose["xyz"] = list(self.xyz)
        if self.rpy is not None:
            pose["rpy"] = list(self.rpy)
        if "xyz" not in pose:
            pose["xyz"] = [0.0, 0.0, 0.0]
        if "rpy" not in pose:
            pose["rpy"] = [0.0, 0.0, 0.0]
        self.pose = pose
        return self


class SceneBody(BaseModel):
    frame: str = "world"
    collision_mode: str = Field(
        "sphere_approx",
        description="sphere_approx | aabb | mesh（mesh 优先 FCL 真三角，否则凸包 GJK）",
    )
    check_self_collision: bool = Field(
        False, description="aabb/mesh 模式下检查非相邻连杆自碰"
    )
    obstacles: list[ObstacleBody] = Field(default_factory=list)


class SceneCatalogApplyBody(BaseModel):
    """Apply a named obstacle scene from the active profile catalog."""

    scene_id: Optional[str] = Field(
        None,
        description="场景 id（省略则用构型 catalog 的 default）",
        examples=["dual_wall"],
    )
    persist: bool = Field(True, description="是否写回用户 scene.yaml 覆盖")
    apply_default_pose: bool = Field(
        False,
        description="切换场景后是否一并返回该场景 default_pose_pair",
    )


class ScenePosePairBody(BaseModel):
    """Resolve a named start/goal pair under a catalog scene."""

    pose_pair_id: str = Field(
        ...,
        description="起终点对 id",
        examples=["r5_demo"],
    )
    scene_id: Optional[str] = Field(
        None,
        description="场景 id（省略则用当前已选场景）",
        examples=["dual_wall"],
    )


class TrajectoryVerifyBody(BaseModel):
    source: str = Field(
        "timed",
        description=(
            "复核对象：timed=时间轨迹采样（默认，与画布播放一致）；"
            "densified=路径加密折线路点；path=规划稀疏路点（通常已在规划时检过）"
        ),
    )
    check_segments: bool = Field(
        True,
        description="true 时额外检查相邻采样之间的关节段（用当前规划 collision_resolution）",
    )
    stride: int = Field(1, ge=1, description="每隔 N 个采样点复查一次（仅作用于点检）")
    max_samples: int = Field(
        0, ge=0, description="最多复查点数；0=不限制（仍受 stride 影响）"
    )
    use_path: bool = Field(
        False,
        description="兼容旧字段：true 等价 source=path（优先用 source）",
    )


class TrajectoryExecutabilityBody(BaseModel):
    """R3 L1：对最近 TimedTrajectory 做 vel/acc/jerk/软限位检查（可覆盖限幅）。"""

    v_lim: Optional[float | list[float]] = Field(
        None, description="速度上限 rad/s；省略则用轨迹 v_max"
    )
    a_lim: Optional[float | list[float]] = Field(
        None, description="加速度上限 rad/s²；省略则用轨迹 a_max"
    )
    j_lim: Optional[float] = Field(
        None,
        ge=0,
        description="加加速度上限 rad/s³；省略则用轨迹 j_max；传入则默认 strict_jerk",
    )
    tol_frac: float = Field(
        0.02, ge=0, le=0.5, description="相对限幅容差（峰值可超 limit*(1+tol)）"
    )
    strict_jerk: Optional[bool] = Field(
        None,
        description="true=jerk 超限计 fault；false=仅 warning；省略则随是否传 j_lim",
    )


class ExecutionExecutabilityBody(BaseModel):
    """R3 L1+L2：带 adapter 方言（默认 ec616_tt）的可执行性检查。"""

    adapter_id: Optional[str] = Field(
        None, description="省略则用构型绑定 / ec616_tt"
    )
    include_tt: bool = Field(
        True, description="true 时额外按 tt_t 重采样检查 Δq / 流速率"
    )
    v_lim: Optional[float | list[float]] = None
    a_lim: Optional[float | list[float]] = None
    j_lim: Optional[float] = Field(None, ge=0)
    tol_frac: float = Field(0.02, ge=0, le=0.5)
    strict_jerk: Optional[bool] = None
    tt_t: Optional[float] = Field(None, gt=0)
    max_delta_deg: Optional[float] = Field(None, gt=0)
    stream_max_rad_s: Optional[float] = Field(None, gt=0)


class ProfileAdapterBody(BaseModel):
    """User-uploaded execution adapter binding for one robot profile (not plugin code)."""

    adapter_id: str = Field(
        ...,
        description="已注册 adapter：cs66_servoj | cs66_trajectory | ec616_tt",
    )
    robot_ip: Optional[str] = Field(None, description="控臂客户端使用的机器人 IP（写入契约，服务端不连臂）")
    primary_port: Optional[int] = Field(
        None, ge=1, le=65535, description="CS 主端口，默认 30001"
    )
    robot_tcp_port: Optional[int] = Field(
        None, ge=1, le=65535, description="EC TCP 端口，默认 54321"
    )
    monitor_port: Optional[int] = Field(
        None, ge=1, le=65535, description="EC monitor 端口，默认 8056"
    )
    servoj_time: Optional[float] = Field(None, gt=0)
    tt_t: Optional[float] = Field(None, gt=0, description="EC TT_init 周期 (s)")
    max_delta_deg: Optional[float] = Field(None, gt=0, description="EC 单步最大 |Δq| (°)")
    response_enable: Optional[int] = Field(None, description="EC TT_init response_enable")
    stream_max_rad_s: Optional[float] = Field(None, gt=0)
    blend_radius: Optional[float] = Field(None, ge=0)
    waypoint_stride: Optional[int] = Field(None, ge=1)
    joint_offset_rad: Optional[list[float]] = None
    joint_signs: Optional[list[float]] = None
    notes: Optional[str] = None


class AdapterPreviewBody(BaseModel):
    adapter_id: Optional[str] = Field(
        None,
        description="省略则用当前构型已上传的 adapter，否则 cs66_servoj",
    )
    include_commands: bool = Field(
        True, description="是否返回命令流抽样（头+尾）；false 仅摘要"
    )
    max_commands: int = Field(
        80, ge=8, le=2000, description="返回命令条数上限（过大时头尾抽样）"
    )
    seed_joints_rad: Optional[list[float]] = Field(
        None, description="可选：假定当前实测关节，用于估计首点偏离"
    )
    servoj_time: Optional[float] = Field(
        None, gt=0, description="cs66_servoj：覆盖 servoj 周期 (s)，默认 0.008"
    )
    tt_t: Optional[float] = Field(
        None, gt=0, description="ec616_tt：TT_init / 重采样周期 (s)"
    )
    max_delta_deg: Optional[float] = Field(
        None, gt=0, description="ec616_tt：单步最大 |Δq| (°)"
    )
    stream_max_rad_s: Optional[float] = Field(
        None, gt=0, description="cs66_servoj / ec616_tt：覆盖流式 |Δq|/dt 上限 (rad/s)"
    )
    blend_radius: Optional[float] = Field(
        None, ge=0, description="cs66_trajectory：中间路点 blend_radius"
    )
    waypoint_stride: Optional[int] = Field(
        None, ge=1, description="cs66_trajectory：从 timed 采样抽稀步长"
    )


class ExecutionPlayBody(BaseModel):
    adapter_id: Optional[str] = Field(
        None,
        description="省略则用当前构型已上传的 adapter，否则 cs66_servoj",
    )
    dry_run: bool = Field(
        True, description="true=Mock 试运行（默认）；false=真机（尚未接线）"
    )
    servoj_time: Optional[float] = Field(None, gt=0)
    blend_radius: Optional[float] = Field(None, ge=0)
    waypoint_stride: Optional[int] = Field(None, ge=1)
    e_max_deg: Optional[float] = Field(3.0, gt=0, description="跟踪误差阈值 (°)")
    lag_max_s: Optional[float] = Field(0.2, ge=0, description="滞后阈值 (s)")
    fault_debounce: Optional[int] = Field(3, ge=1, description="连续超差 tick 数才故障")
    tick_hz: Optional[float] = Field(50.0, gt=1, le=250)
    # Mock knobs
    mock_lag_s: Optional[float] = Field(
        0.0, ge=0, description="Mock：人为反馈滞后 (s)，用于测 TRACKING_LAG"
    )
    mock_noise_rad: Optional[float] = Field(0.0, ge=0)
    mock_inject_estop_at_s: Optional[float] = Field(None, ge=0)
    mock_inject_protective_at_s: Optional[float] = Field(None, ge=0)
    mock_drop_after_s: Optional[float] = Field(None, ge=0)


class ExecutionStopBody(BaseModel):
    reason: str = Field("USER_ABORT", description="停止原因码")


class ExecutionExportBody(BaseModel):
    adapter_id: Optional[str] = Field(
        None, description="省略则用当前构型已上传的 adapter，否则 cs66_servoj"
    )
    servoj_time: Optional[float] = Field(None, gt=0)
    tt_t: Optional[float] = Field(None, gt=0)
    max_delta_deg: Optional[float] = Field(None, gt=0)
    stream_max_rad_s: Optional[float] = Field(None, gt=0)
    blend_radius: Optional[float] = Field(None, ge=0)
    waypoint_stride: Optional[int] = Field(None, ge=1)
    max_commands: int = Field(20000, ge=8, le=50000)
    require_executable: bool = Field(
        False,
        description="R3：true 时先跑可执行性检查；失败 → 409，不交付 commands",
    )


class TelemetryFrame(BaseModel):
    t: Optional[float] = Field(None, description="客户端时间基准 (s)")
    q_rad: Optional[list[float]] = None
    qd_rad_s: Optional[list[float]] = None
    cmd_i: Optional[int] = None
    robot_mode: Optional[str] = None
    protective_stop: Optional[bool] = None
    estop: Optional[bool] = None
    lag_s: Optional[float] = None
    t_nom_followed: Optional[float] = None


class ExecutionAnalyzeBody(BaseModel):
    """拉模式：客户端交卷。"""

    adapter_id: Optional[str] = Field(
        None, description="省略则用当前构型已上传的 adapter，否则 cs66_servoj"
    )
    measured: list[dict[str, Any]] = Field(
        ..., description="完整实测帧列表（至少含 t + q_rad）"
    )
    nominal: Optional[list[dict[str, Any]]] = Field(
        None, description="可选；缺省则按当前轨迹+adapter 再导出名义"
    )
    stop_reason: Optional[str] = Field(None)
    e_max_deg: Optional[float] = Field(3.0, gt=0)
    lag_max_s: Optional[float] = Field(0.2, ge=0)
    fault_debounce: Optional[int] = Field(3, ge=1)
    servoj_time: Optional[float] = Field(None, gt=0)
    blend_radius: Optional[float] = Field(None, ge=0)
    waypoint_stride: Optional[int] = Field(None, ge=1)
    meta: Optional[dict[str, Any]] = None


class ExecutionSessionOpenBody(BaseModel):
    """推模式：开会话。"""

    adapter_id: Optional[str] = Field(
        None, description="省略则用当前构型已上传的 adapter，否则 cs66_servoj"
    )
    include_commands: bool = Field(True)
    e_max_deg: Optional[float] = Field(3.0, gt=0)
    lag_max_s: Optional[float] = Field(0.2, ge=0)
    fault_debounce: Optional[int] = Field(3, ge=1)
    servoj_time: Optional[float] = Field(None, gt=0)
    blend_radius: Optional[float] = Field(None, ge=0)
    waypoint_stride: Optional[int] = Field(None, ge=1)


class ExecutionTelemetryBody(BaseModel):
    frames: list[dict[str, Any]] = Field(
        ..., min_length=1, description="一批遥测快照"
    )


class ExecutionSessionCompleteBody(BaseModel):
    stop_reason: Optional[str] = Field(None)
    measured: Optional[list[dict[str, Any]]] = Field(
        None, description="可选：complete 时再附带一批帧"
    )


class LoginBody(BaseModel):
    username: str
    password: str


class ExportBody(BaseModel):
    job_id: Optional[str] = Field(None, description="可选，须与最近一次规划 job_id 一致")
    views: list[str] = Field(
        default_factory=lambda: ["workspace", "joints", "tree"],
        description="导出视图：workspace | joints | tree",
    )


class ExportJsonBody(BaseModel):
    job_id: Optional[str] = Field(None, description="可选，须与最近一次规划 job_id 一致")
    include_trajectory: bool = Field(
        True, description="是否附带最近 TimedTrajectory（若有）"
    )
    include_samples: bool = Field(
        False, description="轨迹是否包含全量 samples（文件可能较大）"
    )


class CaseDirBody(BaseModel):
    path: str = Field(
        ...,
        description=(
            "案例目录：优先 robot.yaml / scene.yaml / plan_defaults.yaml；"
            "也接受 robot_*.yaml、scene_*.yaml（如 examples/cs66）"
        ),
    )


class PreviewBody(BaseModel):
    q: list[float] = Field(..., description="关节角 (rad)")


class PathFkBody(BaseModel):
    """关节路径 → FK 帧 / EE 折线（供画布叠画，如 R8 MoveIt 结果）。"""

    path: list[list[float]] = Field(
        ...,
        min_length=1,
        description="关节路点序列，每点长度=DOF (rad)",
    )


class JointConvertBody(BaseModel):
    """machine ↔ URDF 关节角批量转换（与画布 / RViz sync 同一公式）。"""

    direction: JointConvertDirection = Field(
        ...,
        description=(
            "machine_to_urdf: q_urdf=sign*(q_machine-offset)；"
            "urdf_to_machine: q_machine=sign*q_urdf+offset"
        ),
        examples=["machine_to_urdf"],
    )
    q: Optional[list[float]] = Field(
        None, description="单组关节角 rad（与 path 二选一）"
    )
    path: Optional[list[list[float]]] = Field(
        None, description="多组关节路点；优先于 q"
    )
    joint_offset_rad: Optional[list[float]] = Field(
        None, description="省略则用当前构型 viz.joint_offset_rad"
    )
    joint_signs: Optional[list[float]] = Field(
        None, description="省略则用当前构型 viz.joint_signs"
    )

    @model_validator(mode="after")
    def _need_q_or_path(self) -> "JointConvertBody":
        if (not self.path) and (self.q is None):
            raise ValueError("必须提供 q 或 path")
        return self


class PoseBody(BaseModel):
    xyz: list[float] = Field(..., min_length=3, max_length=3, description="末端位置 m")
    rpy: list[float] = Field(
        ..., min_length=3, max_length=3, description="末端姿态 rad，RPY"
    )
    seed_q: Optional[list[float]] = Field(None, description="IK 初值关节角")


class CalibrateFkBody(BaseModel):
    q: list[float] = Field(..., description="关节角 rad（示教器/monitor）")
    tcp: Optional[dict[str, Any]] = Field(
        None,
        description="法兰系 TCP {enabled?,pose:{xyz,rpy}}；省略则用构型 tool / 单位变换",
    )
    measured_flange: Optional[Any] = Field(
        None, description="实测法兰 {xyz,rpy?} 或 xyz[]；与 model flange 对比"
    )
    measured_tcp: Optional[Any] = Field(
        None, description="实测 TCP {xyz,rpy?} 或 xyz[]；与 flange×tcp 对比"
    )
    measured_xyz: Optional[list[float]] = Field(
        None,
        min_length=3,
        max_length=3,
        description="兼容旧字段 → measured_flange.xyz；省略则仅返回模型法兰/TCP",
    )
    measured_rpy: Optional[list[float]] = Field(
        None,
        min_length=3,
        max_length=3,
        description="兼容旧字段 → measured_flange.rpy",
    )


class VizCalibBody(BaseModel):
    joint_offset_rad: Optional[list[float]] = Field(None, description="viz 关节偏移 rad")
    joint_signs: Optional[list[float]] = Field(None, description="viz 关节符号")
    mirror_y: Optional[bool] = None
    joint_names: Optional[list[str]] = None
    persist: bool = Field(True, description="写入构型 calibration.yaml")


class ToolBody(BaseModel):
    enabled: bool = False
    name: str = "tool"
    type: str = Field("aabb", description="aabb | sphere（OBB/球包络）；mesh 检测由 use_mesh 控制")
    pose: dict[str, Any] = Field(
        default_factory=lambda: {"xyz": [0.0, 0.0, 0.08], "rpy": [0.0, 0.0, 0.0]},
        description="相对法兰系位姿（OBB 包络中心；mesh 模式几何在法兰系）",
    )
    radius: Optional[float] = Field(0.05, description="sphere 模式半径，或 aabb 参考对角")
    size: Optional[list[float]] = Field(
        default_factory=lambda: [0.08, 0.08, 0.12],
        description="aabb 包络尺寸 [sx,sy,sz] m（use_mesh=false 时使用）",
    )
    use_mesh: bool = Field(
        False,
        description="true=用法兰系夹爪 STL（FCL/GJK）；false=退回 OBB 包络",
    )
    mesh_paths: Optional[list[str]] = Field(
        None,
        description=(
            "工具 STL 路径列表。内置 CS66 EFG-C65 可省略（用固定零件集）；"
            "临时机型必须传绝对路径（或已由 robot.yaml 提供）"
        ),
    )
    mesh_unit: str = Field("m", description="工具 mesh 单位 m|mm")


# ---------------------------------------------------------------------------
# Trajectory (path → timed)
# ---------------------------------------------------------------------------


class TrajectoryParamsBody(BaseModel):
    v_max: Optional[float | list[float]] = Field(
        None, description="关节最大速度 rad/s（标量或每关节）"
    )
    a_max: Optional[float | list[float]] = Field(
        None, description="关节最大加速度 rad/s²（标量或每关节）"
    )
    j_max: Optional[float] = Field(
        None, ge=0, description="关节加加速度上限 rad/s³；0=纯梯形，>0 启用 S 曲线近似"
    )
    speed_scale: Optional[float] = Field(
        None, gt=0, description="整体速度比例（0.5=半速，1=额定）"
    )
    dt: Optional[float] = Field(None, gt=0, description="采样周期 s")
    densify_step: Optional[float] = Field(
        None, gt=0, description="关节空间几何加密步长（L∞，rad）"
    )
    continuity: Optional[str] = Field(
        None, description="coast=连续通过中间点（推荐）；stop=每段停靠"
    )
    method: Optional[str] = Field(
        None, description="trapezoid | scurve（j_max>0 时也会走 scurve）"
    )

    model_config = {
        "json_schema_extra": {
            "examples": [
                {
                    "v_max": 1.0,
                    "a_max": 2.0,
                    "j_max": 15,
                    "speed_scale": 1.0,
                    "dt": 0.02,
                    "densify_step": 0.12,
                    "continuity": "coast",
                    "method": "scurve",
                }
            ]
        }
    }


class TrajectoryGenerateBody(BaseModel):
    params: Optional[TrajectoryParamsBody] = Field(
        None, description="覆盖默认轨迹参数；缺省用服务默认"
    )
    path: Optional[list[list[float]]] = Field(
        None, description="可选：直接传入关节路点；缺省用最近一次成功规划路径"
    )
    include_samples: bool = Field(True, description="响应是否包含完整 samples")


class PathOptimizeBody(BaseModel):
    """R5 白盒：对给定/最近路径做几何优化（短路/光滑/势场），再可选重新赋时。"""

    path: Optional[list[list[float]]] = Field(
        None, description="关节路点；缺省用最近一次规划路径"
    )
    collision_resolution: Optional[float] = Field(
        None, gt=0, description="碰撞采样步长 rad；缺省用规划参数"
    )
    regenerate_trajectory: bool = Field(
        True, description="优化后是否再跑 densify+定时（沿用轨迹默认参数）"
    )
    path_optimize: Optional[dict[str, Any] | bool] = Field(
        True,
        description=(
            "R5 开关或细项：shortcut_rounds / smooth_passes / smooth_alpha / "
            "clearance_passes / clearance_step / shortcut|smooth|clearance bool"
        ),
    )
    extra: Optional[dict[str, Any]] = Field(
        None, description="并入 PlanParams.extra（可与 path_optimize 并存）"
    )


class OptimizeCompareBody(BaseModel):
    """一键对比基线 / R5 / R5+R9（同种子），供前端叠画路径。"""

    start: list[float] = Field(..., description="起点关节 rad")
    goal: list[float] = Field(..., description="终点关节 rad")
    seed: Optional[int] = Field(7, description="三路共用随机种子")
    algorithm: Optional[str] = Field("bi_rrt", description="规划算法")
    max_iterations: Optional[int] = Field(15000, ge=1)
    timeout_s: Optional[float] = Field(60.0, gt=0)
    activate: Optional[str] = Field(
        "r5_r9",
        description="对比后作为 last_result 赋时回放的方案：baseline|r5|r5_r9",
    )
    extra: Optional[dict[str, Any]] = Field(
        None, description="并入 PlanParams.extra（会被各变体的开关覆盖）"
    )


class TrajOptimizeBody(BaseModel):
    """R9 CHOMP-lite：对路径做光滑+障碍势场迭代优化（定时之前）。"""

    path: Optional[list[list[float]]] = Field(
        None, description="关节路点；缺省用最近一次规划路径"
    )
    collision_resolution: Optional[float] = Field(
        None, gt=0, description="碰撞采样步长 rad；缺省用规划参数"
    )
    regenerate_trajectory: bool = Field(
        True, description="优化后是否再跑 densify+定时"
    )
    traj_optimize: Optional[dict[str, Any] | bool] = Field(
        True,
        description=(
            "R9 开关或细项：n_points / max_iters / step_size / "
            "w_smooth / w_obstacle / w_limit / obstacle_epsilon_m"
        ),
    )
    extra: Optional[dict[str, Any]] = Field(
        None, description="并入 PlanParams.extra（可与 traj_optimize 并存）"
    )


class ToppRetimeBody(BaseModel):
    """G9 白盒：固定几何路径 TOPP 重赋时（topp_lite 或 topp_torque）。"""

    method: Optional[str] = Field(
        "topp_lite",
        description="topp_lite | topp_torque（力矩可行化匀减速）",
    )
    dynamics_source: Optional[str] = Field(
        "identified",
        description="topp_torque 时：identified（G11/store）| urdf 对角默认",
    )
    tau_max: Optional[float | list[float]] = Field(
        None,
        description="topp_torque 关节力矩上限 Nm（默认 50 或 per-DOF）",
    )
    dynamics: Optional[dict[str, Any]] = Field(
        None,
        description="topp_torque：覆盖动力学 params.joints",
    )
    path: Optional[list[list[float]]] = Field(
        None, description="关节路点；缺省用最近一次成功规划路径"
    )
    profile: Optional[str] = Field(
        "demo",
        description="限幅档：lab | demo | aggressive；显式 v_max/a_max 可覆盖",
    )
    v_max: Optional[float | list[float]] = Field(
        None, description="关节最大速度 rad/s（覆盖 profile）"
    )
    a_max: Optional[float | list[float]] = Field(
        None, description="关节最大加速度 rad/s²（覆盖 profile）"
    )
    dt: Optional[float] = Field(0.02, gt=0, description="采样周期 s")
    densify_step: Optional[float] = Field(
        0.08, gt=0, description="几何加密步长（关节 L∞，rad）"
    )
    store: bool = Field(True, description="是否写入 last_trajectory")
    compare_only: bool = Field(
        False, description="只对比不覆盖 last_trajectory（隐含 store=false）"
    )
    restore_baseline: bool = Field(
        False, description="恢复 G9 前快照的基线轨迹，忽略其它赋时参数"
    )
    snapshot_baseline: bool = Field(
        True, description="写入 TOPP 前是否快照当前轨迹供 restore"
    )
    verify_collision: bool = Field(True, description="store 后碰撞复核")
    check_executable: bool = Field(True, description="store 后跑 R3 L1 可执行性")
    include_samples: bool = Field(False, description="响应是否附带 TOPP 采样点")


class TrajectorySampleOut(BaseModel):
    t: float = Field(..., description="时间 s")
    q: list[float] = Field(..., description="关节角 rad")
    qd: list[float] = Field(..., description="关节速度 rad/s")
    qdd: list[float] = Field(..., description="关节加速度 rad/s²")


class TimedTrajectoryOut(BaseModel):
    """路径→时间参数化后的可执行轨迹（关节空间折线上定时，不改变几何路径）。"""

    job_id: str
    method: str = Field(..., description="trapezoid-coast | scurve-coast | trapezoid-stop …")
    dt: float
    duration: float = Field(..., description="总时长 s")
    n_samples: int
    v_max: list[float]
    a_max: list[float]
    j_max: float = 0.0
    speed_scale: float = 1.0
    continuity: str = "coast"
    path_waypoints: int
    densified_waypoints: int
    created_at: Optional[str] = None
    warnings: list[str] = Field(default_factory=list)
    collision_verify: Optional[dict[str, Any]] = Field(
        None,
        description="路径→轨迹后的碰撞复核结果（生成时自动；也可 POST .../trajectory/verify）",
    )
    executability: Optional[dict[str, Any]] = Field(
        None,
        description="R3 可执行性报告（生成时自动 L1；也可 POST .../executability）",
    )
    samples: Optional[list[TrajectorySampleOut]] = Field(
        None, description="include_samples=false 时可能省略"
    )


class VideoRecordBody(BaseModel):
    """多机位离线录像：根据最近规划路径/时间轨迹渲染 MP4。"""

    source: str = Field(
        "trajectory",
        description="trajectory=按真实时间采样；path=按路点步进",
    )
    speed: float = Field(1.0, gt=0.05, le=8.0, description="播放倍速（相对真实时间/路点节奏）")
    fps: float = Field(24.0, ge=1, le=60, description="输出帧率")
    width: int = Field(1920, ge=320, le=3840, description="输出宽度；多机位时为整幅分屏宽")
    height: int = Field(1080, ge=240, le=2160, description="输出高度；多机位时为整幅分屏高")
    cameras: Optional[list[Any]] = Field(
        None,
        description='机位列表：预设名 "iso"|"front"|"side"|"top"|"rear"，或 {id,elev,azim,dist}；最多 4 个',
        examples=[["iso", "front", "side", "top"]],
    )
    layout: str = Field(
        "grid",
        description="grid=同帧多机位分屏；sequence=各机位依次完整播放",
    )
    show_path: bool = Field(True, description="叠加路径折线")
    show_traj: bool = Field(True, description="叠加时间轨迹折线")
    max_duration_s: float = Field(
        60.0, gt=0, le=300, description="视频最长秒数（防超长编码）"
    )
    job_id: Optional[str] = Field(None, description="可选，须与最近规划 job_id 一致")

    model_config = {
        "json_schema_extra": {
            "examples": [
                {
                    "source": "trajectory",
                    "speed": 1.0,
                    "fps": 24,
                    "width": 1280,
                    "height": 720,
                    "cameras": ["iso", "front", "side", "top"],
                    "layout": "grid",
                    "show_path": True,
                    "show_traj": True,
                }
            ]
        }
    }


class WorkspaceVizOut(BaseModel):
    """画布预览：几何路径 FK + 时间轨迹 FK（若有）。"""

    job_id: Optional[str] = None
    algorithm: Optional[str] = None
    success: Optional[bool] = None
    path_frames: list[Any] = Field(default_factory=list, description="规划路点 FK")
    traj_frames: list[Any] = Field(default_factory=list, description="时间轨迹采样 FK")
    frames: list[Any] = Field(
        default_factory=list,
        description="兼容字段：优先 timed，否则 path",
    )
    trajectory: Optional[dict[str, Any]] = Field(
        None, description="时间轨迹摘要 duration/dt/method/n_samples"
    )
    obstacles: list[Any] = Field(default_factory=list)
    tool: Optional[dict[str, Any]] = None
    tree: Optional[dict[str, Any]] = None

    model_config = {"extra": "allow"}


class SceneWriteOut(BaseModel):
    frame: str = "world"
    collision_mode: str = "sphere_approx"
    check_self_collision: bool = False
    obstacles: list[Any] = Field(default_factory=list)
    persisted_to: Optional[str] = Field(
        None, description="若 persist=true，用户场景覆盖文件路径"
    )

    model_config = {"extra": "allow"}


class ApiCatalogOut(BaseModel):
    ok: bool = True
    name: str = "arm-planner"
    version: str
    gui: str = "/"
    docs: str = "/docs"
    redoc: str = "/redoc"
    openapi: str = "/openapi.json"
    groups: dict[str, list[str]]
    typical_flow: list[str] = Field(default_factory=list)


class R8ParamsBody(BaseModel):
    """MoveIt/R8 共用参数（专用 REST 与 recipe 不含 action）。"""

    workspace: Optional[str] = Field(
        None, description="ec616_moveit_ws 路径；空则用 EC616_MOVEIT_WS 或同级目录"
    )
    planning_time: float = Field(10.0, gt=0, le=120, description="OMPL 允许规划时间 (s)")
    out_path: str = Field(
        "/tmp/ec616_r5_moveit.json",
        description="plan 输出 JSON 路径",
    )
    compare_out: str = Field(
        "/tmp/ec616_r8_compare.json",
        description="compare 输出 JSON 路径",
    )
    planner_base: str = Field(
        "http://127.0.0.1:7050",
        description="对照用 Arm Planner Base URL",
    )
    planner_id: str = Field(
        "RRTConnectkConfigDefault",
        description="OMPL planner id",
    )
    use_rviz: bool = Field(False, description="launch 时是否启动 RViz2")
    force_relaunch: bool = Field(
        False,
        description="launch 时先停止已有 move_group/RViz 再拉起",
    )
    start: Optional[list[float]] = Field(
        None, description="规划起点关节角 rad（与 GUI「起点」同步）"
    )
    goal: Optional[list[float]] = Field(
        None, description="规划终点关节角 rad（与 GUI「终点」同步）"
    )
    obstacles: Optional[list[Any]] = Field(
        None,
        description="场景障碍列表；空列表=清空；省略则服务端用当前 /api/scene",
    )
    sync_scene: bool = Field(
        True,
        description=(
            "plan/compare/sync/launch 时若未显式传 obstacles，则从当前 Planner 场景同步"
        ),
    )
    timeout_s: Optional[float] = Field(
        None, gt=0, le=600, description="oneshot 超时；默认 plan=90 compare=120"
    )
    motion_plan: Optional[dict[str, Any]] = Field(
        None,
        description="RViz-like MotionPlanRequest 扩展",
    )
    latched_path: Optional[str] = Field(
        None, description="pull_path 锁存 JSON；默认 /tmp/ec616_last_display_path.json"
    )


class R8Body(R8ParamsBody):
    """R8 MoveIt：枚举动作入口（兼容 POST /api/r8/run|preview）。"""

    action: R8Action = Field(
        ...,
        description="launch | stop | plan | compare | sync | status | pull_path",
        examples=["plan"],
    )


R8RecipeId = Literal["smoke", "headless_plan", "sync_plan_pull", "rviz_pull"]


class R8RecipeRunBody(R8ParamsBody):
    """命名 MoveIt 组合：一次请求跑多步 R8 action。"""

    recipe_id: Optional[R8RecipeId] = Field(
        None,
        description="也可走路径参数 /api/r8/recipes/{recipe_id}/run",
    )
    stop_on_fail: bool = Field(True, description="任一步失败则中止后续步骤")


class GplusRunBody(BaseModel):
    """G+ server_service 运行参数。"""

    params: Optional[dict[str, Any]] = Field(
        None, description="模块自定义参数（如 G3.require_executable、G4.dry_plan_default）"
    )


class GplusAnalyzeBody(BaseModel):
    """G+ client_submit 交卷材料。"""

    materials: Optional[dict[str, Any]] = Field(
        None,
        description=(
            "客户端备料：G1 需 measured+nominal|commands；"
            "G2 需 scenario_id+observed_states；"
            "G5 需 tcp + measured_flange / measured_tcp（旧 measured_xyz→法兰）；"
            "G11 需 samples[{t,q,qd,qdd,tau}] 或 dry_run"
        ),
    )


class DynamicsSampleRow(BaseModel):
    t: Optional[float] = Field(None, description="时间戳 (s)")
    q: list[float] = Field(..., description="关节角 (rad)")
    qd: list[float] = Field(..., description="关节速度 (rad/s)")
    qdd: list[float] = Field(..., description="关节加速度 (rad/s²)")
    tau: list[float] = Field(..., description="关节力矩（见 tau_unit）")


class DynamicsRecordSamplesBody(BaseModel):
    samples: list[DynamicsSampleRow] = Field(..., min_length=1)


class DynamicsIdentifyBody(BaseModel):
    samples: Optional[list[DynamicsSampleRow]] = Field(
        None,
        description="省略则使用 record 缓冲",
    )
    method: Literal["ols", "rls"] = Field("ols", description="辨识算法")
    tau_unit: Literal["nm", "permille"] = Field("nm")
    include_gravity: bool = Field(True)
    persist: bool = Field(True, description="成功时写入 dynamics.yaml")
    dry_run: bool = Field(False, description="合成样本自洽演示")


class DynamicsExcitationBody(BaseModel):
    """G11: dedicated multi-sine excitation (replaces start→goal plan for ID)."""

    center_q: Optional[list[float]] = Field(
        None, description="激励中心 (rad)；默认构型 start_q 或限位中点"
    )
    approach_from: Optional[list[float]] = Field(
        None,
        description="仅 include_approach=true 时使用；默认关闭接近段，center_q=当前角即可",
    )
    intensity: Optional[str] = Field(
        "strong",
        description="激励强度档 weak|medium|strong|max|custom；非 custom 时覆盖 amp/ω/v/a/duration",
    )
    duration_s: float = Field(5.0, gt=0.5, le=30.0, description="激励段时长")
    dt: float = Field(0.02, gt=0.004, le=0.05)
    amplitude_rad: Optional[list[float] | float] = Field(
        None, description="每轴幅值 (rad)；intensity≠custom 时由档位填充"
    )
    omega_rad_s: Optional[list[float] | float] = Field(
        None, description="每轴角频率；intensity≠custom 时由档位填充"
    )
    phase_rad: Optional[list[float] | float] = Field(
        None, description="每轴相位 (rad)；默认见激励器"
    )
    v_max: Optional[float | list[float]] = Field(
        None, description="激励速度封顶 (rad/s)；档位可覆盖"
    )
    a_max: Optional[float | list[float]] = Field(
        None, description="激励加速度封顶 (rad/s²)；档位可覆盖"
    )
    limit_margin_deg: float = Field(5.0, ge=0.0, le=30.0, description="关节限位内缩 (°)")
    include_approach: bool = Field(
        False, description="默认关：当前位置即起点；true 时从 approach_from 慢速接到激励"
    )
    approach_duration_s: float = Field(1.5, gt=0.2, le=15.0)
    include_return: bool = Field(
        False,
        description="默认关：通过微调时长使终点贴近起点；true 时附加回程 lerp",
    )
    return_duration_s: float = Field(1.5, gt=0.2, le=15.0)
    require_collision_ok: bool = Field(
        True, description="生成后碰撞复核失败则拒绝（不发布轨迹）"
    )
    store: bool = Field(True, description="写入 last_trajectory 供 export")


class DynamicsParamsPutBody(BaseModel):
    params: dict[str, Any] = Field(..., description="辨识参数字典，须含 joints[]")
    method: Optional[str] = None
    tau_unit: Optional[str] = None
    persist: bool = Field(True)


class GplusBatchBody(BaseModel):
    only_offline_ready: bool = Field(
        True, description="默认只跑 server_service 模块（历史字段名）"
    )
    params_by_id: Optional[dict[str, dict[str, Any]]] = Field(
        None, description="按模块 id 覆盖参数"
    )
