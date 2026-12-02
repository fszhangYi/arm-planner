"""G+ ：工业差距模块（G1–G12）。

架构原则
---------
- **服务端**：提供规划/门禁/诊断等能力服务，以及对客户端交卷材料的**分析**。
- **客户端**：凡真机相关（执行采数、故障注入、示教实测）由 Client 准备材料并提交。
- **禁止**：服务端伪造 measured / 注入结果冒充通过。
"""

from __future__ import annotations

from arm_planner.gplus.registry import (
    MODULES,
    G17_IDS,
    G17_CLIENT_IDS,
    G17_SERVER_IDS,
    get_module,
    list_modules,
    run_module,
    analyze_module,
    run_module_offline,
    run_all_offline,
    run_g17_offline,
    run_server_g17,
    dashboard,
)

__all__ = [
    "MODULES",
    "G17_IDS",
    "G17_CLIENT_IDS",
    "G17_SERVER_IDS",
    "get_module",
    "list_modules",
    "run_module",
    "analyze_module",
    "run_module_offline",
    "run_all_offline",
    "run_g17_offline",
    "run_server_g17",
    "dashboard",
]
