"""Builtin + user-created robot profiles (构型包)."""

from __future__ import annotations

import re
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Optional

import yaml

from arm_planner.paths import examples_dir, profile_config_dir, user_data_dir
from arm_planner.robot.dh import load_robot_yaml

BUILTIN_PROFILES: list[dict[str, Any]] = [
    {
        "id": "elite_ec616",
        "label": "Elite EC616",
        "description": "精英 EC616 标准 DH 构型（内置 URDF/STL，应用默认）",
        "default": True,
        "builtin": True,
        "start_q": [
            3.11804816198,
            -2.044827751637,
            2.061949431599,
            -1.47262155637,
            1.569749129244,
            -0.047088983219,
        ],
        "goal_q": [
            3.178000221786,
            -2.180509647687,
            1.852195762094,
            -1.517022732541,
            1.453126228625,
            -0.209177710852,
        ],
        # R5/R9 compare demo: dual offset walls; baseline zigzag vs R5 shortcut vs R5+R9 dense smooth.
        "r5_demo_start_q": [2.28624, -2.12658, 1.66393, -1.65629, 1.30951, -0.11071],
        "r5_demo_goal_q": [4.06453, -1.68556, 1.8265, -1.86809, 1.15855, -0.00759],
        # Default dialect binding only — robot_ip must be set by user / client (never a lab IP).
        "adapter": {
            "adapter_id": "ec616_tt",
            "robot_tcp_port": 54321,
            "monitor_port": 8056,
            "tt_t": 0.008,
            "max_delta_deg": 2.0,
            "notes": "builtin elite_ec616 → elite.EC TT stream; robot_ip 由客户端填写",
        },
    },
    {
        "id": "demo_6r",
        "label": "示例 6R",
        "description": "DH 六轴示教示例",
        "default": False,
        "builtin": True,
        "start_q": [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        "goal_q": [-0.6, 0.3, 0.2, -0.2, 0.4, 0.1],
    },
    {
        "id": "elite_cs66",
        "label": "Elite CS66",
        "description": "精英 CS66 MDH 构型",
        "default": False,
        "builtin": True,
        "start_q": [3.0423, -1.8483, 1.8505, -2.7710, 4.6625, 0.0060],
        "goal_q": [3.0340, -2.0041, 1.9962, -1.5091, 4.7527, 0.0061],
    },
]

_ID_RE = re.compile(r"^[A-Za-z][A-Za-z0-9_-]{1,63}$")
_RESERVED = {p["id"] for p in BUILTIN_PROFILES}


def validate_profile_id(profile_id: str) -> str:
    pid = str(profile_id or "").strip()
    if not _ID_RE.match(pid):
        raise ValueError(
            "构型 id 须匹配 ^[A-Za-z][A-Za-z0-9_-]{1,63}$（字母开头，字母数字_-）"
        )
    return pid


def user_profiles_root() -> Path:
    path = user_data_dir() / "configs" / "user_profiles"
    path.mkdir(parents=True, exist_ok=True)
    return path


def user_profile_dir(profile_id: str) -> Path:
    safe = validate_profile_id(profile_id)
    path = user_profiles_root() / safe
    return path


def _read_meta(meta_path: Path, fallback_id: str) -> dict[str, Any]:
    data: dict[str, Any] = {}
    if meta_path.exists():
        with meta_path.open("r", encoding="utf-8") as f:
            data = yaml.safe_load(f) or {}
    pid = str(data.get("id") or fallback_id)
    return {
        "id": pid,
        "label": str(data.get("label") or pid),
        "description": str(data.get("description") or "用户创建构型"),
        "default": False,
        "builtin": False,
        "user": True,
        "start_q": list(data.get("start_q") or []),
        "goal_q": list(data.get("goal_q") or []),
        "created_at": data.get("created_at"),
        "updated_at": data.get("updated_at"),
        "path": str(meta_path.parent),
        "adapter": data.get("adapter") if isinstance(data.get("adapter"), dict) else None,
    }


def list_user_profiles() -> list[dict[str, Any]]:
    root = user_profiles_root()
    items: list[dict[str, Any]] = []
    for child in sorted(root.iterdir() if root.exists() else []):
        if not child.is_dir():
            continue
        robot = child / "robot.yaml"
        if not robot.exists():
            continue
        items.append(_read_meta(child / "meta.yaml", child.name))
    return items


def list_all_profiles() -> list[dict[str, Any]]:
    return [dict(p) for p in BUILTIN_PROFILES] + list_user_profiles()


def get_profile_meta(profile_id: str) -> Optional[dict[str, Any]]:
    for p in list_all_profiles():
        if p["id"] == profile_id:
            return p
    return None


def builtin_bundle_paths(profile_id: str) -> tuple[Path, Path, Path]:
    ex = examples_dir()
    if profile_id == "demo_6r":
        return (
            ex / "robot_dh_6r.yaml",
            ex / "scene_table.yaml",
            ex / "plan_defaults.yaml",
        )
    if profile_id == "elite_cs66":
        case = ex / "cs66"
        return (
            case / "robot_cs66.yaml",
            case / "scene_cs66.yaml",
            case / "plan_defaults.yaml",
        )
    if profile_id == "elite_ec616":
        case = ex / "ec616"
        return (
            case / "robot_ec616.yaml",
            case / "scene_ec616.yaml",
            case / "plan_defaults.yaml",
        )
    raise KeyError(profile_id)


def default_empty_scene() -> dict[str, Any]:
    return {
        "frame": "world",
        "collision_mode": "sphere_approx",
        "check_self_collision": False,
        "obstacles": [],
    }


def default_plan_defaults() -> dict[str, Any]:
    builtin = examples_dir() / "plan_defaults.yaml"
    if builtin.exists():
        with builtin.open("r", encoding="utf-8") as f:
            data = yaml.safe_load(f) or {}
        if isinstance(data, dict):
            return data
    return {
        "space": "joint",
        "seed": 42,
        "max_iterations": 8000,
        "goal_tolerance": 0.10,
        "step_size": 0.18,
        "collision_resolution": 0.08,
        "timeout_s": 30,
        "return_tree": False,
        "tree_max_nodes": 2000,
        "strict_params": False,
        "default_algorithm": "bi_rrt",
        "extra": {"goal_bias": 0.25},
    }


def _dump_yaml(path: Path, data: dict[str, Any]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8") as f:
        yaml.safe_dump(data, f, allow_unicode=True, sort_keys=False)


def robot_dict_from_create(body: dict[str, Any]) -> dict[str, Any]:
    """Build robot.yaml dict from create-profile request fields."""
    if body.get("from_path"):
        path = Path(str(body["from_path"]))
        if not path.is_file():
            raise FileNotFoundError(f"robot yaml 不存在: {path}")
        with path.open("r", encoding="utf-8") as f:
            data = yaml.safe_load(f) or {}
        if not isinstance(data, dict):
            raise ValueError("from_path 内容不是 YAML object")
        # allow rename
        if body.get("name"):
            data["name"] = str(body["name"])
        return data

    joint_names = list(body.get("joint_names") or [])
    q_min_raw = body.get("q_min")
    q_max_raw = body.get("q_max")
    if q_min_raw is None or q_max_raw is None:
        raise ValueError("手写构型时 q_min / q_max 必填（或改用 from_path）")
    q_min = [float(x) for x in q_min_raw]
    q_max = [float(x) for x in q_max_raw]
    dh_rows = body.get("dh") or []
    mdh = body.get("mdh")
    dof = int(body.get("dof") or len(joint_names) or len(q_min) or 0)
    source = str(body.get("source") or ("mdh" if mdh else "dh"))

    if not joint_names and dof > 0:
        joint_names = [f"j{i + 1}" for i in range(dof)]
    if dof <= 0:
        dof = len(joint_names)
    if not mdh and not dh_rows:
        raise ValueError("须提供 dh[] 或 mdh（或改用 from_path）")

    data: dict[str, Any] = {
        "name": str(body.get("name") or body.get("id") or "user_robot"),
        "source": source,
        "dof": dof,
        "joint_names": joint_names,
        "q_min": q_min,
        "q_max": q_max,
        "link_radius_approx": float(body.get("link_radius_approx", 0.04)),
        "mesh_unit": str(body.get("mesh_unit") or "m"),
        "urdf_path": body.get("urdf_path"),
        "stl_paths": list(body.get("stl_paths") or []),
        "fk_check_tolerance_m": float(body.get("fk_check_tolerance_m", 0.002)),
    }
    if mdh:
        data["mdh"] = mdh
        data["dh_convention"] = "mdh"
        data["source"] = "mdh"
    else:
        rows = []
        for row in dh_rows:
            if isinstance(row, dict):
                rows.append(
                    {
                        "alpha": float(row.get("alpha", 0.0)),
                        "a": float(row.get("a", 0.0)),
                        "d": float(row.get("d", 0.0)),
                        "theta_offset": float(row.get("theta_offset", 0.0)),
                    }
                )
            else:
                raise ValueError("dh 行须为 object")
        data["dh"] = rows
        data["dh_convention"] = str(body.get("dh_convention") or "standard")

    tool = body.get("tool")
    if isinstance(tool, dict):
        data["tool"] = tool
    return data


def create_user_profile(body: dict[str, Any], *, overwrite: bool = False) -> dict[str, Any]:
    """Persist a new user profile under user_profiles/<id>/ and return meta."""
    pid = validate_profile_id(str(body.get("id") or ""))
    if pid in _RESERVED:
        raise PermissionError(f"不能覆盖内置构型: {pid}")

    dest = user_profile_dir(pid)
    if dest.exists() and (dest / "robot.yaml").exists() and not overwrite:
        raise FileExistsError(f"构型已存在: {pid}（传 overwrite=true 可覆盖）")

    robot_data = robot_dict_from_create(body)
    # Validate by loading through the same path as runtime
    tmp = dest / "_robot.validate.yaml"
    dest.mkdir(parents=True, exist_ok=True)
    try:
        _dump_yaml(tmp, robot_data)
        robot = load_robot_yaml(tmp)
    finally:
        if tmp.exists():
            try:
                tmp.unlink()
            except OSError:
                pass

    dof = int(robot.dof) if hasattr(robot, "dof") else len(robot.joint_names)
    start_q = body.get("start_q")
    goal_q = body.get("goal_q")
    if not isinstance(start_q, list) or len(start_q) != dof:
        start_q = [0.0] * dof
    else:
        start_q = [float(x) for x in start_q]
    if not isinstance(goal_q, list) or len(goal_q) != dof:
        # mild offset from zero for demo planning
        goal_q = [0.0] * dof
        if dof >= 1:
            goal_q[0] = -0.6
        if dof >= 2:
            goal_q[1] = 0.3
    else:
        goal_q = [float(x) for x in goal_q]

    now = datetime.now(timezone.utc).isoformat()
    meta = {
        "id": pid,
        "label": str(body.get("label") or robot_data.get("name") or pid),
        "description": str(body.get("description") or "用户创建构型"),
        "start_q": start_q,
        "goal_q": goal_q,
        "created_at": now,
        "updated_at": now,
        "builtin": False,
        "user": True,
    }
    if overwrite and (dest / "meta.yaml").exists():
        old = _read_meta(dest / "meta.yaml", pid)
        if old.get("created_at"):
            meta["created_at"] = old["created_at"]

    scene = body.get("scene")
    if not isinstance(scene, dict):
        scene = default_empty_scene()
    plan = body.get("plan_defaults")
    if not isinstance(plan, dict):
        plan = default_plan_defaults()

    adapter = body.get("adapter")
    if isinstance(adapter, dict) and adapter.get("adapter_id"):
        meta["adapter"] = normalize_profile_adapter(adapter)

    _dump_yaml(dest / "robot.yaml", robot_data)
    _dump_yaml(dest / "scene.yaml", scene)
    _dump_yaml(dest / "plan_defaults.yaml", plan)
    _dump_yaml(dest / "meta.yaml", meta)

    # Clear stale scene override so next load uses profile bundle scene
    override = profile_config_dir(pid) / "scene.yaml"
    # keep user override if overwrite and they want — only remove when creating fresh
    if not overwrite and override.exists():
        try:
            override.unlink()
        except OSError:
            pass

    out = _read_meta(dest / "meta.yaml", pid)
    out["robot_summary"] = robot.summary().to_dict()
    out["files"] = {
        "robot": str(dest / "robot.yaml"),
        "scene": str(dest / "scene.yaml"),
        "plan_defaults": str(dest / "plan_defaults.yaml"),
        "meta": str(dest / "meta.yaml"),
    }
    return out


def normalize_profile_adapter(spec: dict[str, Any]) -> dict[str, Any]:
    """Validate a user-uploaded adapter binding (registered id + options, not code)."""
    from arm_planner.adapters.registry import ADAPTER_OPT_KEYS, known_adapter_ids

    if not isinstance(spec, dict):
        raise ValueError("adapter 须为 object")
    aid = str(spec.get("adapter_id") or "").strip()
    known = known_adapter_ids()
    if aid not in known:
        raise ValueError(f"未知 adapter：{aid or '(空)'}；可选 {known}")
    stored: dict[str, Any] = {"adapter_id": aid}
    for key in ADAPTER_OPT_KEYS:
        if key not in spec or spec.get(key) is None:
            continue
        stored[key] = spec[key]
    if "primary_port" in stored:
        port = int(stored["primary_port"])
        if port < 1 or port > 65535:
            raise ValueError("primary_port 超出 1–65535")
        stored["primary_port"] = port
    if "robot_ip" in stored:
        stored["robot_ip"] = str(stored["robot_ip"]).strip()
        if not stored["robot_ip"]:
            raise ValueError("robot_ip 不能为空")
    return stored


def set_user_profile_adapter(profile_id: str, spec: dict[str, Any]) -> dict[str, Any]:
    """Attach an adapter binding to an existing user profile (meta.yaml)."""
    pid = validate_profile_id(profile_id)
    if pid in _RESERVED:
        raise PermissionError(f"不能为内置构型指定 adapter: {pid}")
    dest = user_profile_dir(pid)
    if not (dest / "robot.yaml").exists():
        raise FileNotFoundError(f"用户构型不存在: {pid}")
    stored = normalize_profile_adapter(spec)
    meta_path = dest / "meta.yaml"
    data: dict[str, Any] = {}
    if meta_path.exists():
        with meta_path.open("r", encoding="utf-8") as f:
            loaded = yaml.safe_load(f) or {}
        if isinstance(loaded, dict):
            data = loaded
    data["adapter"] = stored
    data["updated_at"] = datetime.now(timezone.utc).isoformat()
    data.setdefault("id", pid)
    _dump_yaml(meta_path, data)
    return {"profile_id": pid, "adapter": stored}


def delete_user_profile(profile_id: str) -> dict[str, Any]:
    pid = validate_profile_id(profile_id)
    if pid in _RESERVED:
        raise PermissionError(f"不能删除内置构型: {pid}")
    dest = user_profile_dir(pid)
    if not dest.exists() or not (dest / "robot.yaml").exists():
        raise FileNotFoundError(f"用户构型不存在: {pid}")
    # remove files
    removed: list[str] = []
    for name in ("robot.yaml", "scene.yaml", "plan_defaults.yaml", "meta.yaml"):
        p = dest / name
        if p.exists():
            p.unlink()
            removed.append(str(p))
    try:
        dest.rmdir()
    except OSError:
        pass
    return {"ok": True, "id": pid, "removed": removed}


def user_bundle_paths(profile_id: str) -> tuple[Path, Path, Path]:
    dest = user_profile_dir(profile_id)
    robot = dest / "robot.yaml"
    scene = dest / "scene.yaml"
    plan = dest / "plan_defaults.yaml"
    if not robot.exists():
        raise FileNotFoundError(f"用户构型缺少 robot.yaml: {profile_id}")
    if not scene.exists():
        _dump_yaml(scene, default_empty_scene())
    if not plan.exists():
        _dump_yaml(plan, default_plan_defaults())
    return robot, scene, plan
