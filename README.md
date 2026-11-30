# Arm Planner

本机 **仿真路径规划工作台**：构型加载 → 场景避障 → 规划与时间轨迹 → 三维回放 → 多机位录像 / HTTP API。

设计与产品文档（均在 [`docs/`](docs/)）：

- [需求说明](docs/需求说明.md) · [概要设计](docs/概要设计.md) · [详细设计](docs/详细设计.md)
- [产品化计划](docs/产品化计划.md) · [易用性改善计划](docs/易用性改善计划.md)
- [2026-11-30 待升级内容](docs/2026-11-30%20待升级内容.md)（R1–R9；R8 见 Linux 文档）
- [R8 Linux Agent 应用介绍](docs/R8-Linux机器Agent应用介绍.md) · [R8 MoveIt 规划](docs/R8-MoveIt实现规划.md)

同一进程提供 **GUI**（`/`）与 **HTTP API**（`/api/*`）；Swagger：`/docs`。

## 环境

```bat
pip install -r requirements.txt
set PYTHONPATH=src
```

## 5 步上手（GUI）

1. 启动服务并打开 GUI  
2. 点顶部 **演示**（或选择构型 `elite_ec616`）  
3. 需要时在三维页绘制障碍；或点 **路径对比** 看 R5/R9 叠画  
4. **运行规划**（或 `Ctrl+Enter`）→ 自动生成时间轨迹  
5. 三维回放；打开 **录像** →「清晰演示」导出 MP4  

可选：顶部 **验收**；**导出演示包 ZIP**；`?` 查看快捷键（含 `Ctrl+Shift+O` 路径对比）。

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
3. `POST /api/plan/run`；对比：`POST /api/plan/optimize-compare`
4. `GET /api/plan/last` · `GET /api/plan/last/trajectory`
5. （可选）`POST /api/plan/last/video` 下载 MP4；`POST /api/plan/export/demo-pack` 演示包 ZIP

客户端 API 验证控制台（`:7051`）：见同级 [`../arm-client`](../arm-client)。

## CS66 / EC616

```bat
set PYTHONPATH=src
python scripts/try_cs66.py
python scripts/try_chomp_r9.py
```

Web 可通过构型 `elite_ec616` / `elite_cs66` 加载。已注册算法：`astar` `prm` `apf` `rrt` `rrt_star` `bi_rrt` `apf_rrt` `bi_apf_rrt` `informed_rrt_star`。

鉴权默认关闭（`config/host.json`）。本服务**不连接真机**。跟踪说明见 [`docs/跟踪监控方案.md`](docs/跟踪监控方案.md)。

## 桌面壳 / 打包

```bat
start_web.bat
start_desktop.bat
win-win-build.bat
```
