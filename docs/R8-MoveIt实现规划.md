# R8 — MoveIt / OMPL 实现规划（Linux 机专用）

| 项 | 内容 |
|----|------|
| 编号 | **R8** |
| 一句话 | 在 **Linux + ROS2** 上为 **Elite EC616** 建立第一套可用的 MoveIt2/OMPL 规划能力，并定义与 Arm Planner 本仓的桥接边界 |
| 实施机器 | **本机 Linux**（Ubuntu 20.04 + ROS2 Foxy；Windows 开发机不背 ROS2 全家桶） |
| 前置阅读 | [`R8-Linux机器Agent应用介绍.md`](R8-Linux机器Agent应用介绍.md)、[`2026-11-30 待升级内容.md`](2026-11-30%20待升级内容.md) §4 / §7.2 / **§7.12** |
| 明确不做 | **R7**（动力学力矩）、**R9**（CHOMP/TrajOpt 全栈，除非合同单列）、**R10**（力控）、**R11**（产线认证） |
| 日期 | 2026-11-30 |
| 本机冻结 | **Foxy + MoveIt 2.2.3**（不以 Humble/Jazzy 为验收面）；切片清单见本仓 §7.12 |

---

## 1. 为什么单独立项到 Linux

| 原因 | 说明 |
|------|------|
| 栈冲突 | Arm Planner 默认是 FastAPI + 自研 RRT；MoveIt2 是 ROS2 节点图 + pluginlib + RViz |
| 工程成本 | URDF→SRDF、碰撞矩阵、OMPL 调参、launch/参数 — 换栈级，不是加一个 Python 函数 |
| ROI | 合同未绑 ROS 时 ROI 中低；**合同或教学交付绑 ROS2/MoveIt 时才翻高** |
| 环境 | Windows 上 ROS2/MoveIt 摩擦大；Ubuntu 22.04/24.04 是常规验收面 |

**结论：** R8 在 Linux 机做；本仓继续维护仿真工作台与 R1–R6 资产。两边用 **明确契约** 交换 `q` / 场景，而不是把 MoveIt 塞进 `src/arm_planner/planners/`。

---

## 2. 目标与非目标

### 2.1 目标（必须）

1. **EC616 MoveIt2 包可构建、可 launch**：加载 `config/models/ec616` 同源 URDF + meshes。  
2. **Planning Group** 覆盖 6 轴臂（建议组名 `arm` / `manipulator`）；末端 link 与法兰/工具约定写清。  
3. **OMPL** 至少一种采样规划器（推荐 `RRTConnect`）能在「桌面+矮墙」类场景求出无碰关节路径。  
4. **RViz2**（或无头 plan 服务）能显示机器人、场景、规划轨迹。  
5. **与 Arm Planner 的桥接说明 + 最小样例**：同一组起终点 `q`，两边都能跑，结果可对比路点数/是否碰。

### 2.2 非目标（本轮不做）

| 项 | 去向 |
|----|------|
| 替换本仓 Web GUI / 废掉自研 RRT | 不在 R8 |
| CHOMP / TrajOpt / STOMP 全代价场 | → R9（另立项） |
| 重力补偿、力矩可行 | → R7（**已宣布不做**） |
| 力控、夹爪闭环抓取 | → R10（**不做**） |
| 安全 PLC / ISO 认证 | → R11（**不做**） |
| 本进程 `TT_add_joint` 真机 | → R1 / arm-client |
| 默认把 CS66 做成第一机型 | 禁止；CS66 仅可选第二包 |

---

## 3. 与本仓流水线的关系

```text
Arm Planner（现有）                    R8 MoveIt2（Linux 新包）
─────────────────                    ──────────────────────
DH FK + BiRRT path                   MoveIt PlanningPipeline
R5 path_optimize（轻量几何）          OMPL（+ 可选简化）
densify + 梯形定时                   Time-parameterization
                                      （MoveIt 自带或本仓复用）
HTTP :7050 / Three.js                ROS2 topics/services + RViz2
```

**建议权威策略（写进包 README）：**

| 场景 | 权威 |
|------|------|
| 产品 GUI / 客户 HTTP 验收 | **仍以 Arm Planner 为准** |
| 合同要求 ROS2/MoveIt 演示 | **以 MoveIt 包为准**，Arm Planner 可作对照 |
| 轨迹定时与执行契约 | 优先继续走本仓 TimedTrajectory / adapters；MoveIt 先交出 **关节 path** |

桥接最小形态（任选其一，优先 A）：

| 方案 | 做法 | 成本 |
|------|------|------|
| **A. 文件/JSON 对照** | 导出 `start_q`/`goal_q`/障碍 AABB；MoveIt 侧脚本读入 plan；结果写回 JSON | 低，推荐第一刀 |
| **B. HTTP 薄网关** | Linux 上小服务：收本仓同款 plan body → 调 MoveIt → 回 `path` | 中 |
| **C. 深集成** | 本仓 `algorithm: moveit_remote` 调 B | 后置，勿第一周做 |

---

## 4. 模型与坐标系约定（EC616）

### 4.1 源文件

| 用途 | 源（本仓） | MoveIt 包内 |
|------|------------|-------------|
| URDF | `config/models/ec616/ec616.urdf` | 复制或 `install` 共享；**改 mesh 路径为 package://** |
| STL | `config/models/ec616/meshes/` | 同包 `meshes/` |
| DH/限位/viz | `config/examples/ec616/robot_ec616.yaml` | SRDF joint limits + 文档注明 `viz.joint_offset_*` |
| 演示场景 | `scene_ec616.yaml`（table + wall） | Planning Scene 世界物体或 `.scene` |

### 4.2 必须写进包文档的坑

1. **`viz.mirror_y: true`**：本仓 Three.js/视频导出用 Y 镜像对齐 DH；MoveIt/RViz **通常不再做 mirror_y**。验收对比时：要么在导出 `q` 前统一到「规划系」，要么明确「MoveIt 显示系 ≠ 本仓画布系」，禁止 silently 混用截图对比。  
2. **关节偏移**：本仓 `joint_offset_rad` / `joint_signs` 用于 URDF 可视化关节角；MoveIt 若直接用 URDF 关节，示教器 `machinePos` ↔ MoveIt `q` 的换算公式必须与本仓一致并文档化。  
3. **工具**：URDF 含 `ft_kwr75_link` + `gripper_centor_link`（AG95，`z=+0.0335`）。Planning tip link 建议二选一写死：`Link6`（法兰）或 `gripper_centor_link`（夹爪），TCP 偏移与本仓 `tool.pose`（包络中心约 `z=0.09`）区分清楚。  
4. **自碰**：本仓 EC616 默认 `check_self_collision: false`。MoveIt SRDF 碰撞矩阵第一版可先禁用相邻连杆自碰，标定后再收紧。

### 4.3 单位

- MoveIt / 本仓规划：**米、弧度**  
- 勿在 R8 包内引入 `TT_add_joint` 的度制，除非单独写「导出给客户端」脚本

---

## 5. 工作切片（建议顺序）

### 里程碑 M0 — 环境冻结（0.5–1 天）

- [ ] 选定 Ubuntu + ROS2 发行版（建议 **22.04 + Humble** 或 **24.04 + Jazzy**，二选一写死）  
- [ ] `ros2 doctor` / 示例 MoveIt demo 可开  
- [ ] 本仓 venv 可 `python -m arm_planner web --port 7050`（对照用）  
- [ ] 记录：内核、ROS、MoveIt2 apt/源码版本 → 写入包 `README.md`

### 里程碑 M1 — EC616 MoveIt 配置包（2–4 天）

- [ ] 建包：`ec616_moveit_config`（或 `elite_ec616_moveit`）+ 可选 `ec616_description`  
- [ ] URDF `package://` 化；`colcon build` 通过  
- [ ] Setup Assistant 或手写：**SRDF**、virtual joint、planning group、end effector  
- [ ] 关节限位与 `robot_ec616.yaml` 的 `q_min`/`q_max` 一致  
- [ ] `demo.launch.py`：RViz2 + move_group 起来，可拖交互标记试规划

### 里程碑 M2 — 场景与 OMPL 可重复用例（1–2 天）

- [ ] 将 `scene_ec616.yaml` 的 table/wall 变成 Planning Scene 障碍（尺寸/位姿与 YAML 一致）  
- [ ] 固定 `r5_demo_start_q` / `r5_demo_goal_q`（见 `robot_ec616.yaml`）脚本化请求 plan  
- [ ] 成功判据：有解、碰撞检测通过、关节不超限  
- [ ] 记录典型：规划耗时、路点数、所用 planner id

### 里程碑 M3 — 与 Arm Planner 对照桥（1–2 天）

- [ ] 脚本：读同一 `start_q`/`goal_q`，调本仓 `POST /api/plan/run`（`bi_rrt`）与 MoveIt plan  
- [ ] 输出对比表：成功与否、路点数、是否穿墙（抽检）  
- [ ] 文档《对照说明》写清坐标系 / mirror_y / tip link 差异  
- [ ] （可选）MoveIt path → JSON，供本仓 `path` 可视化（只读展示）

### 里程碑 M4 — 交付收敛（1 天）

- [ ] 包内 README：安装、launch、演示步骤、已知限制  
- [ ] 本仓 `2026-11-30 待升级内容.md` 进度句更新为「R8 M1–M3 在 Linux 已验收」  
- [ ] 不把 MoveIt 依赖写进本仓 `requirements.txt`

---

## 6. 包结构建议

```text
<ros2_ws>/src/
  ec616_description/
    urdf/ec616.urdf
    meshes/...
    package.xml / CMakeLists.txt or agnostic
  ec616_moveit_config/
    config/
      ec616.srdf
      kinematics.yaml
      ompl_planning.yaml
      joint_limits.yaml
      moveit_controllers.yaml   # 可先 fake
    launch/
      demo.launch.py
    scripts/
      plan_r5_demo.py           # 固定起终点
      compare_with_arm_planner.py
    README.md
```

控制器：第一版用 **fake / demo** 即可；不要为了 R8 去接 EC616 实机 follow_joint_trajectory。

---

## 7. OMPL / 运动学建议初值

| 项 | 初值 | 备注 |
|----|------|------|
| Pipeline | `ompl` | |
| 默认规划器 | `RRTConnect` | 与本仓 `bi_rrt` 叙事接近，便于对照 |
| IK | KDL 或 Trac-IK | 笛卡尔目标仅作可选；主验收用关节目标 |
| 规划时间 | 5–15 s 上限可配 | 与本仓 `timeout_s` 对照写进报告 |
| 简化 | 默认 shortcut 可开 | **不等于** 本仓 R5；勿混称 |

R5（本仓短路/光滑）与 MoveIt 简化都是「折线后处理」，但实现与参数独立；文档里分开写。

---

## 8. 验收清单（Definition of Done）

### 8.1 硬验收

- [ ] 干净 Ubuntu 按 README 可从零 `colcon build` + `demo.launch.py`  
- [ ] EC616 模型在 RViz 完整可见（连杆 + AG95）  
- [ ] 关节空间：`r5_demo_*` 起终点，墙场景下 **RRTConnect 有解**  
- [ ] 直连应穿墙的种子场景下，规划结果 **不穿 wall AABB**（离散抽检或 MoveIt 碰撞）  
- [ ] 与本仓对照脚本跑通并留下一页结果（成功/失败、路点数）

### 8.2 软验收（加分）

- [ ] 无头 CI：`plan_r5_demo.py` 退出码 0  
- [ ] 第二规划器（如 `RRTstar`）可切换  
- [ ] CS66 仅文档说明「可仿照」，无代码也可

### 8.3 失败时的解释义务

规划失败必须能指出：超时 / 起终态碰 / 无解 / IK 失败（若用了笛卡尔）。禁止只打印 `False`。

---

## 9. 风险与对策

| 风险 | 对策 |
|------|------|
| URDF mesh 路径 / 单位不对 | 只用本仓已验证的 `mesh_unit: m` 资源；RViz 目视对基座 |
| 与本仓画布左右镜像不一致 | 文档冻结「对比时是否应用 mirror_y」；截图标注系 |
| tip link / TCP 争论 | SRDF 写死一个 tip；TCP 另表 |
| 范围膨胀到 CHOMP/真机 | 驳回；指向 R9 / R1 |
| 在 Windows 上硬装 ROS | 驳回；本文件约束 Linux |

---

## 10. 回报给本仓的最小文档回写

Linux 侧验收后，在本仓追加或更新：

1. `2026-11-30 待升级内容.md` — R8 进度与 Linux 包路径  
2. （可选）`R8-验收记录.md` — 发行版、commit、对照表  
3. **不要** 把整个 `install/` 空间塞进本仓 git

---

## 11. 一句话给 Agent

在 Linux 上为 **EC616** 做出可演示的 **MoveIt2 + OMPL** 配置包，用本仓 URDF/场景/R5 演示关节角做可重复验收，并与 Arm Planner 做 **路径级对照**；不要重写 Web 工作台，不要做力控/认证/CHOMP 全栈。
