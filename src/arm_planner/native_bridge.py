"""Bridge to optional C++ extension ``arm_planner.arm_planner_native``."""
from __future__ import annotations

import os
from typing import Any, Optional

import numpy as np

_native_mod = None
_native_err: Optional[str] = None

try:
    from arm_planner import arm_planner_native as _native_mod  # type: ignore
except Exception:
    try:
        import arm_planner_native as _native_mod  # type: ignore
    except Exception as exc:  # noqa: BLE001
        _native_err = str(exc)
        _native_mod = None


def native_available() -> bool:
    return _native_mod is not None and bool(getattr(_native_mod, "available", True))


def native_import_error() -> Optional[str]:
    return _native_err


def resolve_backend(requested: Optional[str] = None) -> str:
    """
    Return ``python`` or ``native``.

    Priority: explicit arg > env ARM_PLANNER_BACKEND > default python.
    """
    raw = (requested or os.environ.get("ARM_PLANNER_BACKEND") or "python").strip().lower()
    if raw in {"native", "dll", "cpp", "c++"}:
        if native_available():
            return "native"
        return "python"  # soft fallback; caller may warn
    return "python"


def robot_to_native_dict(robot: Any) -> dict[str, Any]:
    dh_rows = []
    for row in getattr(robot, "dh_rows", []) or []:
        dh_rows.append(
            {
                "alpha": float(row["alpha"]),
                "a": float(row["a"]),
                "d": float(row["d"]),
                "theta_offset": float(row.get("theta_offset", 0.0)),
            }
        )
    tool = getattr(robot, "tool", None)
    tool_d = None
    if tool is not None:
        td = tool.to_dict() if hasattr(tool, "to_dict") else dict(tool)
        tool_d = {
            "enabled": bool(td.get("enabled", False)),
            "type": td.get("type") or "aabb",
            "pose": td.get("pose") or {"xyz": [0, 0, 0], "rpy": [0, 0, 0]},
            "size": td.get("size"),
            "radius": td.get("radius"),
        }
    return {
        "dof": int(robot.dof),
        "convention": str(getattr(robot, "convention", "standard") or "standard"),
        "link_radius": float(getattr(robot, "link_radius_approx", 0.04)),
        "q_min": np.asarray(robot.q_min, dtype=float).tolist(),
        "q_max": np.asarray(robot.q_max, dtype=float).tolist(),
        "dh": dh_rows,
        "tool": tool_d,
    }


def scene_obstacles_to_native(scene: Any) -> list[dict[str, Any]]:
    out: list[dict[str, Any]] = []
    for o in getattr(scene, "obstacles", []) or []:
        if not getattr(o, "enabled", True):
            continue
        typ = getattr(o, "type", "aabb")
        # mesh baked as aabb size in Python collision — treat as aabb if size present
        if typ == "mesh" and getattr(o, "size", None) is not None:
            typ = "aabb"
        item: dict[str, Any] = {
            "type": typ if typ in {"aabb", "sphere"} else "aabb",
            "xyz": list(o.pose.xyz),
            "enabled": True,
        }
        if item["type"] == "sphere":
            item["radius"] = float(o.radius or 0.05)
        else:
            item["size"] = list(o.size or [0.1, 0.1, 0.1])
        out.append(item)
    return out


class NativePlannerSession:
    """Holds a loaded NativeEngine for one robot/scene snapshot."""

    def __init__(self, robot: Any, scene: Any):
        if not native_available():
            raise RuntimeError(f"native backend unavailable: {_native_err}")
        self._eng = _native_mod.NativeEngine()  # type: ignore[union-attr]
        self._eng.load(robot_to_native_dict(robot), scene_obstacles_to_native(scene))
        self.backend = "native"

    def is_state_valid(self, q: list[float] | np.ndarray) -> bool:
        return bool(self._eng.is_state_valid(np.asarray(q, dtype=float).reshape(-1).tolist()))

    def is_segment_valid(
        self, a: list[float] | np.ndarray, b: list[float] | np.ndarray, resolution: float
    ) -> bool:
        return bool(
            self._eng.is_segment_valid(
                np.asarray(a, dtype=float).reshape(-1).tolist(),
                np.asarray(b, dtype=float).reshape(-1).tolist(),
                float(resolution),
            )
        )

    def plan_bi_rrt(
        self,
        start: list[float] | np.ndarray,
        goal: list[float] | np.ndarray,
        params: dict[str, Any],
    ) -> dict[str, Any]:
        return dict(
            self._eng.plan_bi_rrt(
                np.asarray(start, dtype=float).reshape(-1).tolist(),
                np.asarray(goal, dtype=float).reshape(-1).tolist(),
                params,
            )
        )

    def request_cancel(self) -> None:
        self._eng.request_cancel()
