# Arm Planner — 给 Linux 新机器 Agent 的应用介绍

| 项 | 内容 |
|----|------|
| 用途 | 新机器（Linux）上的编码 Agent **先读本文**，建立对本仓的正确心智模型后再做 **R8（MoveIt/OMPL）** |
| 主线机械臂 | Elite **EC616**（内置构型 `elite_ec616`，EC 系列） |
| 对照臂 | Elite CS66（`elite_cs66`）— 仅回归，**不是**升级默认验收臂 |
| 关联 | [`../README.md`](../README.md)、[`需求说明.md`](需求说明.md)、[`详细设计.md`](详细设计.md)、[`2026-11-30 待升级内容.md`](2026-11-30%20待升级内容.md)、[`R8-MoveIt实现规划.md`](R8-MoveIt实现规划.md) |
| 日期 | 2026-11-30 |

---

## 1. 这是什么产品

**Arm Planner** = 本机 **仿真路径规划工作台** + 同进程 **HTTP API**。

典型链路：

```text
加载构型(elite_ec616) → 场景障碍 → 关节空间规划(RRT 族等)
  →（可选）路径几何轻量优化 R5 → densify + 梯形/S 曲线定时
  → 三维回放 / 导出契约 / 录像
```

- GUI：`http://127.0.0.1:7050/`
- Swagger：`http://127.0.0.1:7050/docs`
- 启动：`PYTHONPATH=src python -m arm_planner web --port 7050`

**本服务不连接真机。** `play dry_run=false` → 501。真机执行权在 **arm-client / 控臂进程**（另一仓），不在本进程里写伺服。

---

## 2. Agent 必守边界（读错会做错）

| 事实 | 含义 |
|------|------|
| 交付是仿真工作台 + API，不是 ROS 节点图 | 默认栈 = FastAPI + 自研 Planner；**没有**现成 MoveIt launch |
| 规划权威在 **关节空间 `q`（rad）** | Pose→IK 只是辅助；勿把笛卡尔当成主规划空间 |
| EC616 ≠ CS66 | EC：`elirobots` / `elite.EC`、TCP 54321、monitor 8056、`TT_add_joint(deg)`。CS：`elite_cs_sdk`、30001/30004、`writeServoj(rad)`。**禁止混用** |
| `viz.mirror_y: true`（EC616） | 只纠正 **URDF 网格**进规划系；DH/工具位姿 **不要**再翻一次 Y |
| 工具碰撞 mesh 挂在法兰系 | 可视化可跟 URDF EOAT link；碰撞仍走服务端 FK |
| R7 / R10 / R11 **本仓不做** | 动力学力矩闭环、任务力控、产线安全认证 — 不进本机迭代 |
| **R8 在本 Linux 机做** | MoveIt/OMPL 换栈级工作；Windows 开发机不背 ROS2 全家桶 |

升级 ROI 排序与切片定义见 `2026-11-30 待升级内容.md`。R8 怎么切、怎么验收见 **`R8-MoveIt实现规划.md`**（同目录）。

---

## 3. 仓库地图（Linux 上优先看这些）

```text
arm/   （本仓根）
  README.md                 # 5 步上手
  需求说明.md / 详细设计.md / 概要设计.md
  2026-11-30 待升级内容.md  # R1–R11 ROI；R8 条目与「不做」项
  R8-MoveIt实现规划.md      # ★ 本机 R8 唯一实施规格
  R8-Linux机器Agent应用介绍.md  # 本文
  config/
    examples/ec616/         # robot_ec616.yaml · scene_ec616.yaml · plan_defaults
    models/ec616/           # ec616.urdf + meshes/*.STL（含 AG95）
    examples/cs66/          # 对照，非主验收
  src/arm_planner/
    service.py              # PlanningService（规划/轨迹/标定业务核）
    web/server.py           # FastAPI 路由
    web/static/             # GUI + Three.js viz3d.js
    robot/dh.py             # 标准 DH + tool mesh
    scene/collision.py      # mesh/FCL 或凸包
    planners/               # bi_rrt 等注册表
    trajectory/             # densify、path_geometry(R5)、executability(R3)
    adapters/               # 执行契约方言（EC616 → ec616_tt；真机不在此进程）
  scripts/                  # try_* 冒烟脚本
```

**不要假设** 同级一定有 `arm-client` / `sensors`；R8 第一阶段只需本仓 URDF/场景与规划语义对齐。

---

## 4. EC616 内置资产（R8 第一机型）

| 资产 | 路径 / 键 |
|------|-----------|
| 构型 ID | `elite_ec616` |
| 机器人 YAML | `config/examples/ec616/robot_ec616.yaml` |
| 场景 YAML | `config/examples/ec616/scene_ec616.yaml`（桌面 + 矮立墙，R5 演示） |
| URDF | `config/models/ec616/ec616.urdf` |
| 网格 | `config/models/ec616/meshes/`（连杆 + `AG95.STL`） |
| 关节名 | `Joint1`…`Joint6`；URDF link：`base_link`…`Link6`，末端 `gripper_centor_link` |
| viz 偏移 | `joint_offset_rad` / `joint_signs` / **`mirror_y: true`**（见 robot YAML） |
| DH | `source: dh`，`dh_convention: standard`；与 URDF 有约 cm 级残差，标定见 R6 API |

加载方式（Web 已起时）：

- `POST /api/runtime/load-ec616` 或 `load-profile` → `elite_ec616`
- 模型静态文件常挂在 `/models/ec616/...`

---

## 5. 现有规划流水线（与 MoveIt 的关系）

```text
① BiRRT 等 → 关节折线路点 PlanResult.path
② R5（可选）path_optimize：短路/光滑几何（仍是 path，不是 CHOMP）
③ densify + 梯形/S 曲线 → TimedTrajectory
④ require_collision_ok：赋时轨迹碰了可丢弃 timed，但可保留几何 path 供看
```

**R8 要做的不是** 把 ③ 再包一层叫 MoveIt；而是：

- 在 ROS2 侧建立 **EC616 的 MoveIt2 规划能力**（SRDF、Planning Scene、OMPL）；
- 明确与本仓的 **桥接边界**（谁权威、JSON/`q` 如何进出），见 R8 规划文档。

本仓算法注册名（参考）：`astar` `prm` `apf` `rrt` `rrt_star` `bi_rrt` `apf_rrt` `bi_apf_rrt` `informed_rrt_star`。默认演示多用 **`bi_rrt`**。

---

## 6. 本机（Linux）建议环境

| 层 | 建议 |
|----|------|
| OS | Ubuntu 22.04（ROS2 Humble）或 24.04（Jazzy）— **与所选 ROS2 发行版锁定，写进 R8 验收** |
| 本仓跑通 | Python 3.10+，`pip install -r requirements.txt`，`PYTHONPATH=src`，能 `web --port 7050` |
| R8 栈 | ROS2 + MoveIt2 + 本仓导出的/拷贝的 `ec616.urdf` + meshes |
| 显示 | 有显示器：RViz2；无头：`xvfb` / 仅 launch 测 plan 服务 |
| 真机 | **R8 阶段不要求** 接 EC616；勿在 MoveIt 包里塞 `TT_add_joint` |

克隆/同步本仓后先做「冒烟」再动 MoveIt：

```bash
cd <arm-repo>
python3 -m venv .venv && source .venv/bin/activate
pip install -r requirements.txt
export PYTHONPATH=src
python -m arm_planner algorithms
python -m arm_planner web --port 7050
# 浏览器或 curl：POST load-ec616 → plan/run
```

---

## 7. 进度快照（2026-11-30，避免 Agent 重复造轮子）

| 项 | 状态 |
|----|------|
| R1–R4 | 已落地（EC 契约 / 软件安全 / 可执行性 / HIL 文档向） |
| R5 | 已落地（path 几何轻量优化 + EC616 矮墙演示） |
| R6 | 已落地（`/api/model/calibration*` + 构型 `calibration.yaml`） |
| **R7** | **不做**（重力补偿 / 动力学力矩） |
| **R8** | **本机已落地**（Foxy · `ec616_moveit_ws` · 见 `R8-MoveIt实现规划.md` / §7.12 / `R8-验收记录.md`） |
| R9 | 后置（CHOMP/TrajOpt 全栈）；勿与 R8 抢同一迭代除非合同写明 |
| **R10 / R11** | **不做**（任务力控 / 产线认证） |

---

## 8. Agent 工作守则（短）

1. **先读** `R8-MoveIt实现规划.md`，再改代码；大范围换栈前不要改本仓 `planners/` 去「假装 MoveIt」。  
2. **第一机型永远是 EC616**；CS66 包可后加，不要默认。  
3. 单位：规划 / API **rad**；若对接 EC 真机再转 **deg**（那是 R1/客户端，不是 R8 核心）。  
4. 提交前保证：本仓 Web 规划仍可跑；MoveIt 包可独立 `colcon build` + demo plan。  
5. 不要实现 R7/R10/R11；不要在本机上为「产线认证」或「力控」开新主线。  
6. 文档与 launch 里写清：ROS 发行版、MoveIt2 版本、URDF 来源 commit/路径。

---

## 9. 一句话

你在 Linux 上接手的是：**已能用自研 RRT 族给 EC616 做仿真避障规划的 Arm Planner**；你的任务是按 R8 规划文档，**另起 ROS2/MoveIt2 能力并以 EC616 为第一机型接上**，而不是重写整个 Web 工作台，也不是做力控或安全认证。
