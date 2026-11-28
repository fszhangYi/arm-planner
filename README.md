# arm-planner

机械臂路径规划定制系统（仿真）。设计文档见仓库根目录：`需求说明.md`、`概要设计.md`、`详细设计.md`、`开发计划.md`。

同一进程同时提供 **GUI**（`/`）与 **HTTP API**（`/api/*`）；交互式文档为 **Swagger UI**（`/docs`）。

## 环境

```bat
pip install -r requirements.txt
set PYTHONPATH=src
```

## P0：命令行规划

```bat
python -m arm_planner algorithms

python -m arm_planner plan --start 0,0,0,0,0,0 --goal -0.6,0.3,0.2,-0.2,0.4,0.1 --json
```

默认加载 `config/examples/` 下的 DH 六轴、场景与 RRT 参数。成功时退出码 0，失败为 3。

## P1：Web 界面 + API

```bat
pip install -r requirements.txt
set PYTHONPATH=src
python -m arm_planner web --port 7050
```

启动后入口：

| 用途 | URL |
|------|-----|
| GUI | http://127.0.0.1:7050/ |
| Swagger UI | http://127.0.0.1:7050/docs |
| ReDoc | http://127.0.0.1:7050/redoc |
| API 目录 | http://127.0.0.1:7050/api |
| OpenAPI JSON | http://127.0.0.1:7050/openapi.json |

GUI 顶栏「API」可新开 Swagger。静态资源挂在 `/css`、`/js`、`/icons`、`/vendor`、`/models`，**不**挂到 `/`，以免吞掉 `/docs`。

UI 图标由 `tools/generate_icons.py`（pycairo）生成；结果「三维」页使用 Three.js 显示 FK 轨迹、场景与工具包络。

### 典型 API 流程

1. （可选）`POST /api/runtime/profiles` 按 DH/MDH **创建机械臂构型**（用户目录持久化；或 `from_path` 导入现有 `robot.yaml`）
2. `POST /api/runtime/load-profile`（`demo_6r` / `elite_cs66` / 用户 id）；`GET /api/runtime/profiles` 列出；`DELETE /api/runtime/profiles/{id}` 删用户构型
3. （可选）`PUT /api/model/tool`、`PUT /api/scene`
4. `POST /api/plan/run`（`start` / `goal` 为关节角 rad 数组）
5. `GET /api/plan/last` 或 `GET /api/plan/last/trajectory_fk`
6. （可选）`POST /api/plan/export/json` 落盘规划/轨迹；`GET|POST …/trajectory/verify`
7. （可选执行契约）`POST /api/execution/export` → 控臂客户端本地执行
8. （跟踪）**拉** `POST /api/execution/sessions/analyze`；或 **推**  
   `POST /api/execution/sessions` → `.../telemetry` → `.../complete`  
   自定义案例目录：`POST /api/runtime/load-case` `{ "path" }`

创建构型落盘：`%APPDATA%/arm-planner/configs/user_profiles/<id>/`（`robot.yaml` / `scene.yaml` / `plan_defaults.yaml` / `meta.yaml`）。Swagger 见 `/docs` → `runtime` → `POST /api/runtime/profiles`。

本服务**不连接真机**（不读 30004、不写 reverse）。跟踪说明见 [`跟踪监控方案.md`](跟踪监控方案.md)。

分组：`system` / `auth` / `model` / `scene` / `plan` / `trajectory` / `execution` / `runtime`。  
请求体 Schema 见 `src/arm_planner/web/api_models.py` 与 `/docs`。

## sensors-arm CS66 试跑

Elite CS66 MDH 来自 `sensors-arm` 的 `elite_cs66` 剖面，已写入 `config/examples/cs66/`。

```bat
set PYTHONPATH=src
python scripts/try_cs66.py
python -m arm_planner plan --robot config/examples/cs66/robot_cs66.yaml --scene config/examples/cs66/scene_cs66.yaml --defaults config/examples/cs66/plan_defaults.yaml --start 3.0423,-1.8483,1.8505,-2.7710,4.6625,0.0060 --goal 3.0340,-2.0041,1.9962,-1.5091,4.7527,0.0061
```

Web / API 可通过构型选择或 `load-profile` 加载同一案例；有 `sensors-arm` 模型目录时画布可显示 CS66 URDF 网格。

已注册算法：`astar` `prm` `apf` `rrt` `rrt_star` `bi_rrt` `apf_rrt` `bi_apf_rrt` `informed_rrt_star`。

登录默认关闭（`config/host.json` 中 `auth_enabled`）；开启后访问 `/login`，默认账号见同文件。`/docs`、`/redoc`、`/openapi.json`、`/api`、`/api/health` 在鉴权开启时仍为公开路径。

## P3：启动脚本 / 桌面壳

```bat
start_web.bat
start_desktop.bat
```

`desktop --ui` 需要安装 `PyQt5` 与 `PyQtWebEngine`；未安装时自动回退系统浏览器。  
网页「安全退出」会调用 `POST /api/shutdown` 结束进程。CLI / 桌面启动时会打印 GUI、Swagger、API 三类 URL。

## P4：Windows 打包入口

根目录 `win-win-build.bat` → `packaging/build_windows.ps1`。

要求：官方 CPython（拒绝 conda Qt）、可装 PyInstaller。产物名带时间戳。  
可选仿真桥接：`adapters/coppelia.py`、`matlab_bridge.py`、`ros_bridge.py`（按确认单启用，默认未实现）。
