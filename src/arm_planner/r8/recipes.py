"""Named MoveIt/R8 API compositions (multi-action recipes).

These are server-side orchestration helpers on top of :class:`R8Bridge`.
Clients may call individual dedicated endpoints or run a recipe in one shot.
"""

from __future__ import annotations

from typing import Any, Optional

from .bridge import ACTIONS, R8Bridge, R8JobResult


# Recipe ids exposed via GET/POST /api/r8/recipes*
RECIPE_SMOKE = "smoke"
RECIPE_HEADLESS_PLAN = "headless_plan"
RECIPE_RVIZ_PULL = "rviz_pull"
RECIPE_SYNC_PLAN_PULL = "sync_plan_pull"

RECIPE_DEFS: dict[str, dict[str, Any]] = {
    RECIPE_SMOKE: {
        "id": RECIPE_SMOKE,
        "title": "R8 smoke（无 ROS 也可）",
        "summary": "status only — 验证 workspace / bridge 契约",
        "needs_ros": False,
        "steps": ["status"],
        "safe": True,
    },
    RECIPE_HEADLESS_PLAN: {
        "id": RECIPE_HEADLESS_PLAN,
        "title": "无头规划",
        "summary": "sync → plan → pull_path（需 move_group；可不启 RViz）",
        "needs_ros": True,
        "steps": ["sync", "plan", "pull_path"],
        "safe": False,
    },
    RECIPE_SYNC_PLAN_PULL: {
        "id": RECIPE_SYNC_PLAN_PULL,
        "title": "同步·规划·拉回",
        "summary": "与 headless_plan 相同步骤；别名强调 UI 三键流程",
        "needs_ros": True,
        "steps": ["sync", "plan", "pull_path"],
        "safe": False,
    },
    RECIPE_RVIZ_PULL: {
        "id": RECIPE_RVIZ_PULL,
        "title": "拉回 RViz 路径",
        "summary": "pull_path — 读取 /display_planned_path 锁存并转 machine 空间",
        "needs_ros": True,
        "steps": ["pull_path"],
        "safe": False,
    },
}


def list_recipes() -> dict[str, Any]:
    return {
        "ok": True,
        "recipes": [dict(v) for v in RECIPE_DEFS.values()],
        "actions": list(ACTIONS),
    }


def get_recipe(recipe_id: str) -> Optional[dict[str, Any]]:
    meta = RECIPE_DEFS.get(str(recipe_id or "").strip())
    return dict(meta) if meta else None


def run_recipe(
    bridge: R8Bridge,
    recipe_id: str,
    *,
    kwargs: Optional[dict[str, Any]] = None,
    stop_on_fail: bool = True,
) -> dict[str, Any]:
    """Execute a named recipe; returns aggregated step results."""
    meta = get_recipe(recipe_id)
    if meta is None:
        return {
            "ok": False,
            "error": "unknown_recipe",
            "recipe_id": recipe_id,
            "known": sorted(RECIPE_DEFS.keys()),
        }
    kw = dict(kwargs or {})
    steps_out: list[dict[str, Any]] = []
    last_viz: Any = None
    overall_ok = True
    for action in meta["steps"]:
        result: R8JobResult = bridge.run(action, **kw)
        step = {
            "action": result.action,
            "ok": bool(result.ok),
            "returncode": result.returncode,
            "elapsed_s": result.elapsed_s,
            "stdout_tail": (result.stdout or "")[-1500:],
            "stderr_tail": (result.stderr or "")[-800:],
            "detail": result.detail,
        }
        if isinstance(result.detail, dict) and result.detail.get("viz") is not None:
            last_viz = result.detail.get("viz")
            step["viz"] = last_viz
        steps_out.append(step)
        if not result.ok:
            overall_ok = False
            if stop_on_fail:
                break
    return {
        "ok": overall_ok,
        "recipe_id": meta["id"],
        "title": meta["title"],
        "needs_ros": meta["needs_ros"],
        "steps": steps_out,
        "viz": last_viz,
        "workspace": str(bridge.workspace),
        "n_ok": sum(1 for s in steps_out if s.get("ok")),
        "n_steps": len(steps_out),
    }
