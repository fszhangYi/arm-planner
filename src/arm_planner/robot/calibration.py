"""R6 calibration helpers: FK check, viz/TCP snapshot, URDF inertia audit.

Does not invent TCP/URDF — operates on the already-loaded robot model and
optional measured samples from the teach pendant / monitor.
"""
from __future__ import annotations

import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Any, Optional

import numpy as np

from arm_planner.robot.pose_math import T_from_pose, pose_from_T, rot_log


def fk_sample_error(
    robot: Any,
    q: list[float] | np.ndarray,
    *,
    measured_xyz: Optional[list[float]] = None,
    measured_rpy: Optional[list[float]] = None,
) -> dict[str, Any]:
    """Compare model FK(q) against an optional measured flange/TCP pose."""
    q_a = np.asarray(q, dtype=float).reshape(-1)
    if q_a.size != int(robot.dof):
        raise ValueError(f"q 维度必须为 {robot.dof}")
    T = robot.endeffector(q_a)
    model = pose_from_T(T)
    out: dict[str, Any] = {
        "q": q_a.tolist(),
        "model_pose": model,
        "model_ee": model["xyz"],
    }
    if measured_xyz is None:
        out["ok"] = True
        out["message"] = "仅返回模型 FK；未提供实测位姿"
        return out
    xyz = [float(v) for v in measured_xyz]
    rpy = [float(v) for v in (measured_rpy or [0.0, 0.0, 0.0])]
    Tm = T_from_pose(xyz, rpy)
    dp = Tm[:3, 3] - T[:3, 3]
    dw = rot_log(Tm[:3, :3] @ T[:3, :3].T)
    pos_err = float(np.linalg.norm(dp))
    rot_err = float(np.linalg.norm(dw))
    out.update(
        {
            "measured_pose": {"xyz": xyz, "rpy": rpy},
            "pos_err_m": pos_err,
            "rot_err_rad": rot_err,
            "pos_err_mm": pos_err * 1000.0,
            "rot_err_deg": float(np.degrees(rot_err)),
            "ok": pos_err <= 5e-3 and rot_err <= 2e-2,
            "message": (
                f"FK vs 实测: pos {pos_err*1000:.2f} mm, "
                f"rot {np.degrees(rot_err):.2f}°"
            ),
        }
    )
    return out


def viz_calibration_dict(robot: Any) -> dict[str, Any]:
    """Snapshot of viz offsets used to align URDF display with machine joints."""
    return {
        "joint_names": list(
            getattr(robot, "viz_joint_names", None) or getattr(robot, "joint_names", [])
        ),
        "joint_offset_rad": [
            float(x) for x in (getattr(robot, "viz_joint_offset_rad", None) or [])
        ],
        "joint_signs": [
            float(x) for x in (getattr(robot, "viz_joint_signs", None) or [])
        ],
        "mirror_y": bool(getattr(robot, "viz_mirror_y", False)),
    }


def apply_viz_calibration(robot: Any, data: dict[str, Any]) -> dict[str, Any]:
    """Update in-memory viz offsets (persist separately)."""
    if "joint_offset_rad" in data and data["joint_offset_rad"] is not None:
        offs = [float(x) for x in data["joint_offset_rad"]]
        if len(offs) != int(robot.dof):
            raise ValueError(f"joint_offset_rad 长度须为 {robot.dof}")
        robot.viz_joint_offset_rad = offs
    if "joint_signs" in data and data["joint_signs"] is not None:
        signs = [float(x) for x in data["joint_signs"]]
        if len(signs) != int(robot.dof):
            raise ValueError(f"joint_signs 长度须为 {robot.dof}")
        robot.viz_joint_signs = signs
    if "mirror_y" in data and data["mirror_y"] is not None:
        robot.viz_mirror_y = bool(data["mirror_y"])
    if "joint_names" in data and data["joint_names"] is not None:
        names = [str(x) for x in data["joint_names"]]
        if len(names) != int(robot.dof):
            raise ValueError(f"joint_names 长度须为 {robot.dof}")
        robot.viz_joint_names = names
    return viz_calibration_dict(robot)


def tool_tcp_dict(robot: Any) -> dict[str, Any]:
    tool = getattr(robot, "tool", None)
    if tool is None:
        return {"enabled": False}
    if hasattr(robot, "tool_dict"):
        return robot.tool_dict()
    return tool.to_dict() if hasattr(tool, "to_dict") else {"enabled": bool(tool)}


def audit_urdf_inertia(urdf_path: str | Path | None) -> dict[str, Any]:
    """Report whether URDF inertial blocks look present / placeholder."""
    if not urdf_path:
        return {
            "ok": False,
            "usable": False,
            "message": "无 URDF 路径",
            "links": [],
        }
    path = Path(urdf_path)
    if not path.exists():
        return {
            "ok": False,
            "usable": False,
            "message": f"URDF 不存在: {path}",
            "links": [],
        }
    tree = ET.parse(path)
    root = tree.getroot()
    links: list[dict[str, Any]] = []
    missing = 0
    placeholder = 0
    for link in root.findall("link"):
        name = str(link.get("name") or "")
        inertial = link.find("inertial")
        if inertial is None:
            missing += 1
            links.append({"name": name, "has_inertial": False})
            continue
        mass_el = inertial.find("mass")
        mass = float(mass_el.get("value")) if mass_el is not None else 0.0
        iner = inertial.find("inertia")
        ixx = float(iner.get("ixx")) if iner is not None else 0.0
        iyy = float(iner.get("iyy")) if iner is not None else 0.0
        izz = float(iner.get("izz")) if iner is not None else 0.0
        is_ph = mass <= 1e-9 or (ixx + iyy + izz) <= 1e-12
        if is_ph:
            placeholder += 1
        links.append(
            {
                "name": name,
                "has_inertial": True,
                "mass": mass,
                "ixx": ixx,
                "iyy": iyy,
                "izz": izz,
                "placeholder_like": is_ph,
            }
        )
    usable = missing == 0 and placeholder == 0
    return {
        "ok": True,
        "path": str(path),
        "n_links": len(links),
        "missing_inertial": missing,
        "placeholder_like": placeholder,
        "usable": usable,
        "message": (
            "惯性块齐全且非占位"
            if usable
            else f"缺 inertial {missing} · 疑似占位 {placeholder}（未辨识，不可直接用于动力学）"
        ),
        "links": links,
    }


def resolve_robot_urdf_path(robot: Any) -> Optional[Path]:
    raw = getattr(robot, "urdf_path", None)
    if raw:
        p = Path(str(raw))
        if p.exists():
            return p
    try:
        from arm_planner.paths_models import (
            packaged_models_dir,
            resolve_ec616_models_dir,
        )

        name = str(getattr(robot, "name", "") or "").lower()
        if "ec616" in name:
            root = resolve_ec616_models_dir()
            if root is not None:
                cand = root / "ec616.urdf"
                if cand.exists():
                    return cand
        if "cs66" in name:
            cand = packaged_models_dir() / "cs66" / "cs66.urdf"
            if cand.exists():
                return cand
    except Exception:
        pass
    return None
