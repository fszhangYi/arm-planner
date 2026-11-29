from __future__ import annotations

from pathlib import Path
from typing import Any

import yaml

from arm_planner.types import Obstacle, Pose, SceneState


def _pose_from_dict(data: dict[str, Any] | None) -> Pose:
    data = data or {}
    return Pose(
        xyz=[float(x) for x in (data.get("xyz") or [0.0, 0.0, 0.0])],
        rpy=[float(x) for x in (data.get("rpy") or [0.0, 0.0, 0.0])],
    )


def obstacle_from_dict(data: dict[str, Any]) -> Obstacle:
    # Accept both pose:{xyz,rpy} and top-level xyz/rpy (GUI / canvas payloads).
    pose_data = dict(data.get("pose") or {})
    if data.get("xyz") is not None:
        pose_data["xyz"] = data["xyz"]
    if data.get("rpy") is not None:
        pose_data["rpy"] = data["rpy"]
    return Obstacle(
        id=str(data["id"]),
        type=data.get("type", "aabb"),
        pose=_pose_from_dict(pose_data),
        radius=float(data["radius"]) if data.get("radius") is not None else None,
        size=[float(x) for x in data["size"]] if data.get("size") is not None else None,
        mesh_path=data.get("mesh_path"),
        enabled=bool(data.get("enabled", True)),
    )


def scene_from_dict(data: dict[str, Any]) -> SceneState:
    obstacles = [obstacle_from_dict(o) for o in (data.get("obstacles") or [])]
    return SceneState(
        frame=str(data.get("frame") or "world"),
        obstacles=obstacles,
        collision_mode=data.get("collision_mode") or "sphere_approx",
        check_self_collision=bool(data.get("check_self_collision", False)),
    )


def load_scene_yaml(path: str | Path) -> SceneState:
    path = Path(path)
    with path.open("r", encoding="utf-8") as f:
        data = yaml.safe_load(f) or {}
    return scene_from_dict(data)


def scene_to_yaml_dict(scene: SceneState) -> dict[str, Any]:
    return scene.to_dict()


def save_scene_yaml(path: str | Path, scene: SceneState) -> Path:
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    data = scene_to_yaml_dict(scene)
    with path.open("w", encoding="utf-8") as f:
        yaml.safe_dump(data, f, allow_unicode=True, sort_keys=False, default_flow_style=False)
    return path