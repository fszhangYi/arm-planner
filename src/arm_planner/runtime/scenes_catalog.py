"""Named obstacle scenes + start/goal pose pairs under a robot profile.

Hierarchy: profile → scenes[] → pose_pairs[].
Catalog lives at config/examples/<case>/scenes/catalog.yaml (builtin)
or user_profiles/<id>/scenes/catalog.yaml (user).
"""

from __future__ import annotations

from pathlib import Path
from typing import Any, Optional

import yaml

from arm_planner.paths import examples_dir
from arm_planner.runtime.profiles import (
    BUILTIN_PROFILES,
    get_profile_meta,
    user_profile_dir,
)


def _profile_case_dir(profile_id: str) -> Optional[Path]:
    """Directory that holds robot/scene YAML for a profile."""
    meta = get_profile_meta(profile_id)
    if meta is None:
        return None
    if meta.get("builtin"):
        if profile_id == "demo_6r":
            return examples_dir()
        if profile_id == "elite_cs66":
            return examples_dir() / "cs66"
        if profile_id == "elite_ec616":
            return examples_dir() / "ec616"
        return None
    dest = user_profile_dir(profile_id)
    return dest if dest.exists() else None


def catalog_path(profile_id: str) -> Optional[Path]:
    case = _profile_case_dir(profile_id)
    if case is None:
        return None
    path = case / "scenes" / "catalog.yaml"
    return path if path.is_file() else None


def _read_yaml(path: Path) -> dict[str, Any]:
    with path.open("r", encoding="utf-8") as f:
        data = yaml.safe_load(f) or {}
    return data if isinstance(data, dict) else {}


def _normalize_pose_pair(raw: dict[str, Any], idx: int) -> dict[str, Any]:
    pid = str(raw.get("id") or f"pose_{idx + 1}").strip()
    start = raw.get("start_q") or []
    goal = raw.get("goal_q") or []
    out: dict[str, Any] = {
        "id": pid,
        "label": str(raw.get("label") or pid),
        "description": str(raw.get("description") or ""),
        "start_q": [float(x) for x in start] if isinstance(start, list) else [],
        "goal_q": [float(x) for x in goal] if isinstance(goal, list) else [],
    }
    if raw.get("seed") is not None:
        try:
            out["seed"] = int(raw["seed"])
        except (TypeError, ValueError):
            pass
    # Hard detour presets often need raw BiRRT (R5 shortcut would erase zigzags).
    if "path_optimize" in raw:
        out["path_optimize"] = bool(raw.get("path_optimize"))
    if raw.get("raw_path") is not None:
        out["raw_path"] = bool(raw.get("raw_path"))
    return out


def _normalize_scene_entry(
    raw: dict[str, Any], idx: int, *, case_dir: Path
) -> dict[str, Any]:
    sid = str(raw.get("id") or f"scene_{idx + 1}").strip()
    pairs_raw = raw.get("pose_pairs") or []
    pairs = [
        _normalize_pose_pair(p, i)
        for i, p in enumerate(pairs_raw)
        if isinstance(p, dict)
    ]
    source = raw.get("source") or raw.get("scene_file")
    source_path: Optional[str] = None
    if source:
        p = Path(str(source))
        if not p.is_absolute():
            # Resolve relative to scenes/ first, then case dir.
            cand = case_dir / "scenes" / p
            if not cand.is_file():
                cand = case_dir / p
            p = cand
        source_path = str(p.resolve()) if p.is_file() else str(p)

    scene_body: dict[str, Any] = {}
    for key in ("frame", "collision_mode", "check_self_collision", "obstacles"):
        if key in raw:
            scene_body[key] = raw[key]

    return {
        "id": sid,
        "label": str(raw.get("label") or sid),
        "description": str(raw.get("description") or ""),
        "source": source_path,
        "inline": scene_body if scene_body else None,
        "default_pose_pair": str(raw.get("default_pose_pair") or "").strip() or None,
        "pose_pairs": pairs,
    }


def load_catalog(profile_id: str) -> dict[str, Any]:
    """Return catalog dict for a profile (synthetic fallback if file missing)."""
    case = _profile_case_dir(profile_id)
    path = catalog_path(profile_id)
    if path is not None and case is not None:
        raw = _read_yaml(path)
        scenes_raw = raw.get("scenes") or []
        scenes = [
            _normalize_scene_entry(s, i, case_dir=case)
            for i, s in enumerate(scenes_raw)
            if isinstance(s, dict)
        ]
        default = str(raw.get("default") or raw.get("default_scene") or "").strip()
        if not default and scenes:
            default = scenes[0]["id"]
        return {
            "ok": True,
            "profile_id": profile_id,
            "catalog_path": str(path),
            "default_scene": default,
            "scenes": scenes,
        }

    # Synthetic single-scene catalog from profile meta + packaged scene file.
    meta = get_profile_meta(profile_id) or {}
    start = list(meta.get("start_q") or [])
    goal = list(meta.get("goal_q") or [])
    pairs: list[dict[str, Any]] = []
    if start and goal:
        pairs.append(
            {
                "id": "teach",
                "label": "示教起终点",
                "description": "构型默认示教起终点",
                "start_q": [float(x) for x in start],
                "goal_q": [float(x) for x in goal],
            }
        )
    demo_s = meta.get("r5_demo_start_q")
    demo_g = meta.get("r5_demo_goal_q")
    if isinstance(demo_s, list) and isinstance(demo_g, list):
        pairs.append(
            {
                "id": "r5_demo",
                "label": "演示绕障起终点",
                "description": "R5/R9 对比演示",
                "start_q": [float(x) for x in demo_s],
                "goal_q": [float(x) for x in demo_g],
                "seed": 7,
            }
        )

    source: Optional[str] = None
    if case is not None:
        for name in (
            f"scene_{profile_id.replace('elite_', '')}.yaml",
            "scene.yaml",
            "scene_table.yaml",
        ):
            cand = case / name
            if cand.is_file():
                source = str(cand.resolve())
                break
        if source is None and profile_id == "demo_6r":
            cand = examples_dir() / "scene_table.yaml"
            if cand.is_file():
                source = str(cand.resolve())

    scene = {
        "id": "default",
        "label": str(meta.get("label") or profile_id) + " 默认场景",
        "description": "构型打包场景（无 scenes/catalog.yaml）",
        "source": source,
        "inline": None
        if source
        else {
            "frame": "world",
            "collision_mode": "sphere_approx",
            "check_self_collision": False,
            "obstacles": [],
        },
        "default_pose_pair": pairs[0]["id"] if pairs else None,
        "pose_pairs": pairs,
    }
    return {
        "ok": True,
        "profile_id": profile_id,
        "catalog_path": None,
        "default_scene": "default",
        "scenes": [scene],
    }


def find_scene(catalog: dict[str, Any], scene_id: str) -> Optional[dict[str, Any]]:
    for sc in catalog.get("scenes") or []:
        if sc.get("id") == scene_id:
            return sc
    return None


def find_pose_pair(
    scene: dict[str, Any], pose_pair_id: str
) -> Optional[dict[str, Any]]:
    for pp in scene.get("pose_pairs") or []:
        if pp.get("id") == pose_pair_id:
            return pp
    return None


def resolve_scene_dict(scene_entry: dict[str, Any]) -> dict[str, Any]:
    """Materialize a scene YAML/dict ready for PlannerService.set_scene / load_scene."""
    source = scene_entry.get("source")
    if source:
        path = Path(str(source))
        if not path.is_file():
            raise FileNotFoundError(f"场景文件不存在: {path}")
        data = _read_yaml(path)
        if not isinstance(data, dict):
            raise ValueError(f"场景 YAML 不是 object: {path}")
        return data
    inline = scene_entry.get("inline")
    if isinstance(inline, dict) and inline:
        return dict(inline)
    return {
        "frame": "world",
        "collision_mode": "sphere_approx",
        "check_self_collision": False,
        "obstacles": [],
    }


def catalog_summary_for_profiles() -> dict[str, int]:
    """Helper: scene counts per known profile (debug / docs)."""
    out: dict[str, int] = {}
    for p in BUILTIN_PROFILES:
        cat = load_catalog(p["id"])
        out[p["id"]] = len(cat.get("scenes") or [])
    return out
