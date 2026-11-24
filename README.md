# arm-planner

机械臂路径规划定制系统（仿真）。设计文档见仓库根目录三份 md。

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

## P1：Web 界面

```bat
pip install -r requirements.txt
set PYTHONPATH=src
python -m arm_planner web --port 7050
```

浏览器打开 `http://127.0.0.1:7050/`，可加载示例并运行规划、算法对比与 PNG 导出。  
UI 图标由 `tools/generate_icons.py`（pycairo）生成；结果「三维」页使用 Three.js 显示 FK 轨迹。

## sensors-arm CS66 试跑

Elite CS66 MDH 来自 `sensors-arm` 的 `elite_cs66` 剖面，已写入 `config/examples/cs66/`。

```bat
set PYTHONPATH=src
python scripts/try_cs66.py
python -m arm_planner plan --robot config/examples/cs66/robot_cs66.yaml --scene config/examples/cs66/scene_cs66.yaml --defaults config/examples/cs66/plan_defaults.yaml --start 3.0423,-1.8483,1.8505,-2.7710,4.6625,0.0060 --goal 3.0340,-2.0041,1.9962,-1.5091,4.7527,0.0061
```

Web 页可点「CS66」加载同一案例。

已注册算法：`astar` `prm` `apf` `rrt` `rrt_star` `bi_rrt` `apf_rrt` `bi_apf_rrt` `informed_rrt_star`。

登录默认关闭（`config/host.json` 中 `auth_enabled`）；开启后访问 `/login`，默认账号见同文件。

## P3：启动脚本 / 桌面壳

```bat
start_web.bat
start_desktop.bat
```

`desktop --ui` 需要安装 `PyQt5` 与 `PyQtWebEngine`；未安装时自动回退系统浏览器。  
网页「安全退出」会调用 `POST /api/shutdown` 结束进程。

## P4：Windows 打包入口

根目录 `win-win-build.bat` → `packaging/build_windows.ps1`。

要求：官方 CPython（拒绝 conda Qt）、可装 PyInstaller。产物名带时间戳。  
可选仿真桥接：`adapters/coppelia.py`、`matlab_bridge.py`、`ros_bridge.py`（按确认单启用，默认未实现）。
