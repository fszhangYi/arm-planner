# Arm Planner

本机 **仿真路径规划工作台**：构型加载 → 场景避障 → 规划与时间轨迹 → 三维回放 → 多机位录像 / HTTP API。

设计与产品化文档：`需求说明.md`、`概要设计.md`、`详细设计.md`、`产品化计划.md`、`易用性改善计划.md`。

同一进程提供 **GUI**（`/`）与 **HTTP API**（`/api/*`）；Swagger：`/docs`。

## 环境

```bat
pip install -r requirements.txt
set PYTHONPATH=src
```

## 5 步上手（GUI）

1. 启动服务并打开 GUI  
2. 点顶部 **演示**（或选择构型）  
3. 需要时在三维页绘制障碍，确认起终点  
4. **运行规划**（或 `Ctrl+Enter`）→ 自动生成时间轨迹  
5. 三维回放；打开 **录像** →「清晰演示」导出 MP4  

可选：顶部 **验收** 勾选交付项；**导出演示包 ZIP**；`?` 查看快捷键。

```bat
python -m arm_planner web --port 7050
```

| 用途 | URL |
|------|-----|
| GUI | http://127.0.0.1:7050/ |
| Swagger | http://127.0.0.1:7050/docs |
| API 目录 | http://127.0.0.1:7050/api |

底栏显示监听 IP、访问地址与本地日期时间。

## 命令行规划

```bat
python -m arm_planner algorithms
python -m arm_planner plan --start 0,0,0,0,0,0 --goal -0.6,0.3,0.2,-0.2,0.4,0.1 --json
```

## 典型 API 流程

1. `POST /api/runtime/profiles` 或 `POST /api/runtime/load-case` / `load-profile`
2. （可选）`PUT /api/model/tool`、`PUT /api/scene`
3. `POST /api/plan/run`
4. `GET /api/plan/last` · `GET /api/plan/last/trajectory`
5. （可选）`POST /api/plan/last/video` 下载 MP4；`POST /api/plan/export/demo-pack` 演示包 ZIP

客户端 API 验证控制台（`:7051`）：见同级 [`../arm-client`](../arm-client)（[`产品化计划.md`](../arm-client/产品化计划.md)、[`易用性改善计划.md`](../arm-client/易用性改善计划.md)）。案例包：`../arm-client/config/cases/README.md`（`elite_ec616` / `cs66_client`）。

## CS66 内置试跑

```bat
set PYTHONPATH=src
python scripts/try_cs66.py
```

Web 可通过构型 `elite_cs66` 加载；有 `sensors-arm` 模型目录时画布显示 URDF。

已注册算法：`astar` `prm` `apf` `rrt` `rrt_star` `bi_rrt` `apf_rrt` `bi_apf_rrt` `informed_rrt_star`。

鉴权默认关闭（`config/host.json`）。本服务**不连接真机**。跟踪说明见 `跟踪监控方案.md`。

## 桌面壳 / 打包

```bat
start_web.bat
start_desktop.bat
win-win-build.bat
```
