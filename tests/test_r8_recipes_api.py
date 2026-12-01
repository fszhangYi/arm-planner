"""Unit tests for MoveIt/R8 recipes (no ROS required)."""

from __future__ import annotations

from arm_planner.r8.recipes import RECIPE_DEFS, get_recipe, list_recipes, run_recipe
from arm_planner.r8.bridge import R8Bridge, R8JobResult


def test_list_recipes_contains_smoke_and_headless():
    out = list_recipes()
    assert out["ok"] is True
    ids = {r["id"] for r in out["recipes"]}
    assert {"smoke", "headless_plan", "rviz_pull", "sync_plan_pull"} <= ids


def test_get_recipe_unknown():
    assert get_recipe("nope") is None
    assert get_recipe("smoke")["steps"] == ["status"]


class _StubBridge(R8Bridge):
    def __init__(self):
        # skip real init lock/workspace if heavy — call object.__init__ lightly
        self._calls: list[str] = []
        self._workspace = type(self).mro()[1].__dict__.get  # placeholder
        from pathlib import Path

        self._workspace = Path("/tmp")
        self._lock = __import__("threading").RLock()
        self._launch_proc = None
        self._rviz_proc = None

    def run(self, action: str, **kwargs):  # type: ignore[override]
        self._calls.append(action)
        return R8JobResult(
            ok=True,
            action=action,
            command=f"stub:{action}",
            returncode=0,
            stdout="ok",
            detail={"viz": {"path": [[0.0] * 6]} if action == "pull_path" else {}},
        )


def test_run_recipe_smoke_stub():
    br = _StubBridge()
    out = run_recipe(br, "smoke")
    assert out["ok"] is True
    assert out["recipe_id"] == "smoke"
    assert br._calls == ["status"]


def test_run_recipe_headless_stub():
    br = _StubBridge()
    out = run_recipe(br, "headless_plan", kwargs={"start": [0.0] * 6})
    assert out["ok"] is True
    assert br._calls == ["sync", "plan", "pull_path"]
    assert out.get("viz") is not None


def test_run_recipe_unknown():
    br = _StubBridge()
    out = run_recipe(br, "missing")
    assert out["ok"] is False
    assert out["error"] == "unknown_recipe"


def test_recipe_defs_steps_are_known_actions():
    from arm_planner.r8 import ACTIONS

    for meta in RECIPE_DEFS.values():
        for step in meta["steps"]:
            assert step in ACTIONS
