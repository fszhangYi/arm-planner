from __future__ import annotations

import math
from typing import Any

import numpy as np


def rpy_to_matrix(rpy: np.ndarray) -> np.ndarray:
    """Intrinsic XYZ (roll-pitch-yaw) → rotation matrix."""
    r, p, y = [float(v) for v in np.asarray(rpy, dtype=float).reshape(3)]
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    return np.array(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ],
        dtype=float,
    )


def matrix_to_rpy(R: np.ndarray) -> np.ndarray:
    """Rotation matrix → intrinsic XYZ rpy."""
    R = np.asarray(R, dtype=float).reshape(3, 3)
    sp = float(np.clip(-R[2, 0], -1.0, 1.0))
    pitch = math.asin(sp)
    if abs(math.cos(pitch)) < 1e-8:
        roll = 0.0
        yaw = math.atan2(-R[0, 1], R[1, 1])
    else:
        roll = math.atan2(R[2, 1], R[2, 2])
        yaw = math.atan2(R[1, 0], R[0, 0])
    return np.array([roll, pitch, yaw], dtype=float)


def pose_from_T(T: np.ndarray) -> dict[str, Any]:
    T = np.asarray(T, dtype=float).reshape(4, 4)
    xyz = T[:3, 3].tolist()
    rpy = matrix_to_rpy(T[:3, :3]).tolist()
    return {"xyz": [float(v) for v in xyz], "rpy": [float(v) for v in rpy]}


def T_from_pose(xyz: list[float], rpy: list[float]) -> np.ndarray:
    T = np.eye(4, dtype=float)
    T[:3, :3] = rpy_to_matrix(np.asarray(rpy, dtype=float))
    T[:3, 3] = np.asarray(xyz, dtype=float).reshape(3)
    return T


def rot_log(R: np.ndarray) -> np.ndarray:
    """Rotation matrix → rotation vector (axis-angle * angle)."""
    R = np.asarray(R, dtype=float).reshape(3, 3)
    cos_th = float(np.clip((np.trace(R) - 1.0) * 0.5, -1.0, 1.0))
    th = math.acos(cos_th)
    if th < 1e-8:
        return np.zeros(3, dtype=float)
    w = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]], dtype=float)
    return (th / (2.0 * math.sin(th))) * w


def _pose_errors(target_T: np.ndarray, T: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    dp = target_T[:3, 3] - T[:3, 3]
    dw = rot_log(target_T[:3, :3] @ T[:3, :3].T)
    return dp, dw


def ik_numeric(
    robot: Any,
    target_T: np.ndarray,
    seed_q: np.ndarray,
    *,
    max_iters: int = 80,
    pos_w: float = 1.0,
    rot_w: float = 0.35,
    step: float = 1e-4,
    damp: float = 1e-3,
    pos_tol: float = 1e-3,
    rot_tol: float = 1e-2,
) -> tuple[np.ndarray, bool, float]:
    """Damped least-squares IK (position + orientation). Returns q, ok, residual.

    ``ok`` uses physical tolerances (default 1 mm / ~0.57°), not the weighted residual alone.
    Seed is accepted immediately when already within tolerance (FK→UI→IK round-trip).
    """
    q = np.asarray(seed_q, dtype=float).reshape(-1).copy()
    q = robot.clamp(q)
    target_T = np.asarray(target_T, dtype=float).reshape(4, 4)

    def _pack(qq: np.ndarray) -> tuple[float, float, float, np.ndarray, np.ndarray]:
        T = robot.endeffector(qq)
        dp, dw = _pose_errors(target_T, T)
        pos_err = float(np.linalg.norm(dp))
        rot_err = float(np.linalg.norm(dw))
        weighted = float(np.linalg.norm(np.concatenate([pos_w * dp, rot_w * dw])))
        return weighted, pos_err, rot_err, dp, dw

    best_q = q.copy()
    best_err, best_pos, best_rot, _, _ = _pack(best_q)
    if best_pos <= pos_tol and best_rot <= rot_tol:
        return best_q, True, best_err

    for _ in range(max_iters):
        weighted, pos_err, rot_err, dp, dw = _pack(q)
        if weighted < best_err:
            best_err = weighted
            best_pos = pos_err
            best_rot = rot_err
            best_q = q.copy()
        if pos_err <= pos_tol and rot_err <= rot_tol:
            return q, True, weighted
        T = robot.endeffector(q)
        J = np.zeros((6, q.size), dtype=float)
        for i in range(q.size):
            dq = np.zeros_like(q)
            dq[i] = step
            Tp = robot.endeffector(robot.clamp(q + dq))
            dpp = (Tp[:3, 3] - T[:3, 3]) / step
            dwp = rot_log(Tp[:3, :3] @ T[:3, :3].T) / step
            J[:, i] = np.concatenate([pos_w * dpp, rot_w * dwp])
        err = np.concatenate([pos_w * dp, rot_w * dw])
        H = J.T @ J + damp * np.eye(q.size)
        try:
            dq = np.linalg.solve(H, J.T @ err)
        except np.linalg.LinAlgError:
            break
        q = robot.clamp(q + dq)

    ok = best_pos <= pos_tol and best_rot <= rot_tol
    return best_q, ok, best_err
