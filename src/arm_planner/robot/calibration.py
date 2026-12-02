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
    has_rpy = measured_rpy is not None
    rpy = [float(v) for v in measured_rpy] if has_rpy else [0.0, 0.0, 0.0]
    Tm = T_from_pose(xyz, rpy)
    dp = Tm[:3, 3] - T[:3, 3]
    pos_err = float(np.linalg.norm(dp))
    out.update(
        {
            "measured_pose": {"xyz": xyz, "rpy": list(rpy) if has_rpy else None},
            "pos_err_m": pos_err,
            "pos_err_mm": pos_err * 1000.0,
            "orientation_checked": has_rpy,
        }
    )
    if has_rpy:
        dw = rot_log(Tm[:3, :3] @ T[:3, :3].T)
        rot_err = float(np.linalg.norm(dw))
        out.update(
            {
                "rot_err_rad": rot_err,
                "rot_err_deg": float(np.degrees(rot_err)),
                "ok": pos_err <= 5e-3 and rot_err <= 2e-2,
                "message": (
                    f"FK vs 实测: pos {pos_err*1000:.2f} mm, "
                    f"rot {np.degrees(rot_err):.2f}°"
                ),
            }
        )
    else:
        out.update(
            {
                "rot_err_rad": None,
                "rot_err_deg": None,
                "ok": pos_err <= 5e-3,
                "message": (
                    f"FK vs 实测: pos {pos_err*1000:.2f} mm"
                    "（未提供 measured_rpy，仅卡位置）"
                ),
            }
        )
    return out


def _normalize_pose_dict(raw: Any) -> Optional[dict[str, Any]]:
    """Accept {xyz,rpy?} or bare xyz list → {xyz, rpy|None}."""
    if raw is None:
        return None
    if isinstance(raw, (list, tuple)) and len(raw) >= 3:
        return {"xyz": [float(raw[0]), float(raw[1]), float(raw[2])], "rpy": None}
    if isinstance(raw, dict):
        xyz = raw.get("xyz")
        if xyz is None and raw.get("measured_xyz") is not None:
            xyz = raw.get("measured_xyz")
        if xyz is None or not isinstance(xyz, (list, tuple)) or len(xyz) < 3:
            return None
        rpy = raw.get("rpy")
        if rpy is None:
            rpy = raw.get("measured_rpy")
        out: dict[str, Any] = {
            "xyz": [float(xyz[0]), float(xyz[1]), float(xyz[2])],
            "rpy": None,
        }
        if rpy is not None and isinstance(rpy, (list, tuple)) and len(rpy) >= 3:
            out["rpy"] = [float(rpy[0]), float(rpy[1]), float(rpy[2])]
        return out
    return None


def _normalize_tcp(raw: Any, robot: Any) -> dict[str, Any]:
    """TCP in flange frame. Missing → robot.tool if enabled, else identity disabled."""
    if isinstance(raw, dict):
        pose = raw.get("pose") if isinstance(raw.get("pose"), dict) else raw
        xyz = pose.get("xyz") if isinstance(pose, dict) else None
        rpy = pose.get("rpy") if isinstance(pose, dict) else None
        if xyz is not None and isinstance(xyz, (list, tuple)) and len(xyz) >= 3:
            enabled = bool(raw.get("enabled", True))
            return {
                "enabled": enabled,
                "pose": {
                    "xyz": [float(xyz[0]), float(xyz[1]), float(xyz[2])],
                    "rpy": [float(v) for v in (rpy or [0.0, 0.0, 0.0])][:3]
                    if rpy is not None
                    else [0.0, 0.0, 0.0],
                },
                "source": "materials",
            }
    tool = getattr(robot, "tool", None)
    if tool is not None and bool(getattr(tool, "enabled", False)):
        pose = getattr(tool, "pose", None)
        xyz = list(getattr(pose, "xyz", [0.0, 0.0, 0.0]) or [0.0, 0.0, 0.0])
        rpy = list(getattr(pose, "rpy", [0.0, 0.0, 0.0]) or [0.0, 0.0, 0.0])
        return {
            "enabled": True,
            "pose": {"xyz": [float(x) for x in xyz[:3]], "rpy": [float(x) for x in rpy[:3]]},
            "source": "robot.tool",
            "name": getattr(tool, "name", "tool"),
        }
    return {
        "enabled": False,
        "pose": {"xyz": [0.0, 0.0, 0.0], "rpy": [0.0, 0.0, 0.0]},
        "source": "identity",
    }


def _err_vs_model(
    T_model: np.ndarray,
    measured: Optional[dict[str, Any]],
    *,
    tol_pos: float,
    tol_rot: float,
) -> dict[str, Any]:
    model = pose_from_T(T_model)
    out: dict[str, Any] = {
        "model": model,
        "measured": measured,
        "checked": measured is not None,
        "ok": True,
        "pos_err_m": None,
        "pos_err_mm": None,
        "rot_err_rad": None,
        "rot_err_deg": None,
        "orientation_checked": False,
    }
    if measured is None:
        out["message"] = "未提交实测，仅返回模型位姿"
        return out
    xyz = measured["xyz"]
    has_rpy = measured.get("rpy") is not None
    rpy = measured["rpy"] if has_rpy else [0.0, 0.0, 0.0]
    Tm = T_from_pose(xyz, rpy)
    pos_err = float(np.linalg.norm(Tm[:3, 3] - T_model[:3, 3]))
    out["pos_err_m"] = pos_err
    out["pos_err_mm"] = pos_err * 1000.0
    out["orientation_checked"] = has_rpy
    if has_rpy:
        rot_err = float(np.linalg.norm(rot_log(Tm[:3, :3] @ T_model[:3, :3].T)))
        out["rot_err_rad"] = rot_err
        out["rot_err_deg"] = float(np.degrees(rot_err))
        out["ok"] = pos_err <= tol_pos and rot_err <= tol_rot
        out["message"] = (
            f"pos {pos_err*1000:.2f} mm, rot {np.degrees(rot_err):.2f}°"
        )
    else:
        out["ok"] = pos_err <= tol_pos
        out["message"] = f"pos {pos_err*1000:.2f} mm（仅位置）"
    return out


def fk_flange_tcp_check(
    robot: Any,
    q: list[float] | np.ndarray,
    *,
    tcp: Optional[dict[str, Any]] = None,
    measured_flange: Any = None,
    measured_tcp: Any = None,
    tol_pos: float = 5e-3,
    tol_rot: float = 2e-2,
) -> dict[str, Any]:
    """Model flange FK and flange×TCP vs optional measured flange / TCP poses."""
    q_a = np.asarray(q, dtype=float).reshape(-1)
    if q_a.size != int(robot.dof):
        raise ValueError(f"q 维度必须为 {robot.dof}")

    if hasattr(robot, "_flange_T"):
        T_flange = np.asarray(robot._flange_T(q_a), dtype=float)
    else:
        T_flange = np.asarray(robot.endeffector(q_a), dtype=float)

    tcp_n = _normalize_tcp(tcp, robot)
    T_tcp_offset = T_from_pose(tcp_n["pose"]["xyz"], tcp_n["pose"]["rpy"])
    T_tcp = T_flange @ T_tcp_offset

    mf = _normalize_pose_dict(measured_flange)
    mt = _normalize_pose_dict(measured_tcp)

    flange = _err_vs_model(T_flange, mf, tol_pos=tol_pos, tol_rot=tol_rot)
    tip = _err_vs_model(T_tcp, mt, tol_pos=tol_pos, tol_rot=tol_rot)

    # Measured consistency: flange×tcp vs measured_tcp (when both measured given).
    consistency: Optional[dict[str, Any]] = None
    if mf is not None and mt is not None and tcp_n.get("enabled"):
        rpy_f = mf["rpy"] if mf.get("rpy") is not None else [0.0, 0.0, 0.0]
        T_pred = T_from_pose(mf["xyz"], rpy_f) @ T_tcp_offset
        consistency = _err_vs_model(T_pred, mt, tol_pos=tol_pos, tol_rot=tol_rot)
        consistency["note"] = "measured_flange × tcp vs measured_tcp"

    checks = []
    if mf is not None:
        checks.append(bool(flange.get("ok")))
    if mt is not None:
        checks.append(bool(tip.get("ok")))
    if not checks:
        # 仅查模型法兰 / flange×TCP，不算失败（R6 无实测查询）
        ok = True
        message = "仅返回模型法兰/TCP；未提供 measured_flange / measured_tcp"
    else:
        ok = all(checks)
        bits = []
        if mf is not None:
            bits.append(f"flange {flange.get('message')}")
        if mt is not None:
            bits.append(f"tcp {tip.get('message')}")
        message = "；".join(bits)

    return {
        "q": q_a.tolist(),
        "tcp": tcp_n,
        "flange": flange,
        "tcp_pose": tip,
        "measured_consistency": consistency,
        "ok": ok,
        "message": message,
        # Back-compat aliases (flange-first).
        "model_ee": flange["model"]["xyz"],
        "model_pose": flange["model"],
        "pos_err_m": flange.get("pos_err_m")
        if mf is not None
        else tip.get("pos_err_m"),
        "pos_err_mm": flange.get("pos_err_mm")
        if mf is not None
        else tip.get("pos_err_mm"),
    }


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
