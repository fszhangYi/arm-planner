from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import numpy as np
import yaml

from arm_planner.types import RobotSummary


def _rotx(alpha: float) -> np.ndarray:
    c, s = np.cos(alpha), np.sin(alpha)
    return np.array(
        [
            [1.0, 0.0, 0.0, 0.0],
            [0.0, c, -s, 0.0],
            [0.0, s, c, 0.0],
            [0.0, 0.0, 0.0, 1.0],
        ],
        dtype=float,
    )


def _rotz(theta: float) -> np.ndarray:
    c, s = np.cos(theta), np.sin(theta)
    return np.array(
        [
            [c, -s, 0.0, 0.0],
            [s, c, 0.0, 0.0],
            [0.0, 0.0, 1.0, 0.0],
            [0.0, 0.0, 0.0, 1.0],
        ],
        dtype=float,
    )


def _transl(x: float = 0.0, y: float = 0.0, z: float = 0.0) -> np.ndarray:
    t = np.eye(4, dtype=float)
    t[0, 3] = x
    t[1, 3] = y
    t[2, 3] = z
    return t


def dh_transform(alpha: float, a: float, d: float, theta: float) -> np.ndarray:
    """Standard DH: RotZ(theta) * TransZ(d) * TransX(a) * RotX(alpha)."""
    return _rotz(theta) @ _transl(z=d) @ _transl(x=a) @ _rotx(alpha)


@dataclass
class DHRobot:
    name: str
    joint_names: list[str]
    q_min: np.ndarray
    q_max: np.ndarray
    dh_rows: list[dict[str, float]]
    link_radius_approx: float = 0.04
    warnings: list[str] = field(default_factory=list)
    source: str = "dh"
    convention: str = "standard"  # standard | mdh (Elite CS MDH)

    @property
    def dof(self) -> int:
        return len(self.joint_names)

    def summary(self) -> RobotSummary:
        return RobotSummary(
            name=self.name,
            dof=self.dof,
            joint_names=list(self.joint_names),
            q_min=self.q_min.tolist(),
            q_max=self.q_max.tolist(),
            source="dh" if self.convention == "standard" else "dh",
            has_collision_geometry=False,
            warnings=list(self.warnings),
        )

    def in_limits(self, q: np.ndarray) -> bool:
        q = np.asarray(q, dtype=float).reshape(-1)
        if q.shape[0] != self.dof:
            return False
        return bool(np.all(q >= self.q_min - 1e-9) and np.all(q <= self.q_max + 1e-9))

    def clamp(self, q: np.ndarray) -> np.ndarray:
        return np.clip(np.asarray(q, dtype=float).reshape(-1), self.q_min, self.q_max)

    def fk(self, q: np.ndarray) -> list[np.ndarray]:
        q = np.asarray(q, dtype=float).reshape(-1)
        if q.shape[0] != self.dof:
            raise ValueError(f"q length {q.shape[0]} != dof {self.dof}")
        frames: list[np.ndarray] = [np.eye(4, dtype=float)]
        t = np.eye(4, dtype=float)
        if self.convention == "mdh":
            # Elite CS modified DH: T *= RotX(alpha) * Trans(a,0,d) * RotZ(q)
            for i, row in enumerate(self.dh_rows):
                alpha = float(row["alpha"])
                a = float(row["a"])
                d = float(row["d"])
                theta = float(q[i] + row.get("theta_offset", 0.0))
                ti = _rotx(alpha) @ _transl(x=a, z=d) @ _rotz(theta)
                t = t @ ti
                frames.append(t.copy())
            return frames
        for i, row in enumerate(self.dh_rows):
            theta = float(q[i] + row.get("theta_offset", 0.0))
            ti = dh_transform(
                float(row["alpha"]),
                float(row["a"]),
                float(row["d"]),
                theta,
            )
            t = t @ ti
            frames.append(t.copy())
        return frames

    def endeffector(self, q: np.ndarray) -> np.ndarray:
        return self.fk(q)[-1]

    def approx_link_spheres(self, q: np.ndarray) -> list[tuple[np.ndarray, float]]:
        frames = self.fk(q)
        spheres: list[tuple[np.ndarray, float]] = []
        r = float(self.link_radius_approx)
        for i in range(1, len(frames)):
            p0 = frames[i - 1][:3, 3]
            p1 = frames[i][:3, 3]
            mid = 0.5 * (p0 + p1)
            spheres.append((mid, r))
            spheres.append((p1, r * 0.8))
        return spheres


def _precheck(data: dict[str, Any]) -> tuple[list[str], list[str]]:
    errors: list[str] = []
    warnings: list[str] = []
    dof = int(data.get("dof", 0))
    names = list(data.get("joint_names") or [])
    q_min = list(data.get("q_min") or [])
    q_max = list(data.get("q_max") or [])
    dh = list(data.get("dh") or [])
    mdh = data.get("mdh")
    source = str(data.get("source") or "dh")
    if dof <= 0:
        errors.append("dof must be positive")
    if len(names) != dof:
        errors.append("joint_names length mismatch")
    if len(q_min) != dof or len(q_max) != dof:
        errors.append("q_min/q_max length mismatch")
    else:
        for i, (lo, hi) in enumerate(zip(q_min, q_max)):
            if float(lo) >= float(hi):
                errors.append(f"q_min[{i}] >= q_max[{i}]")
    if source in {"dh", "mdh"}:
        if mdh:
            for key in ("alpha_rad", "a_m", "d_m"):
                vals = list((mdh or {}).get(key) or [])
                if len(vals) != dof:
                    errors.append(f"mdh.{key} length mismatch")
        elif len(dh) != dof:
            errors.append("dh rows length mismatch")
    if not data.get("urdf_path") and source == "urdf":
        errors.append("urdf_path required for urdf source")
    if not data.get("has_collision_geometry", False):
        warnings.append("no mesh collision geometry; using link sphere approximation")
    return errors, warnings


def _rows_from_mdh(mdh: dict[str, Any]) -> list[dict[str, float]]:
    alpha = list(mdh["alpha_rad"])
    a = list(mdh["a_m"])
    d = list(mdh["d_m"])
    offs = list(mdh.get("theta_offset") or [0.0] * len(alpha))
    rows = []
    for i in range(len(alpha)):
        rows.append(
            {
                "alpha": float(alpha[i]),
                "a": float(a[i]),
                "d": float(d[i]),
                "theta_offset": float(offs[i] if i < len(offs) else 0.0),
            }
        )
    return rows


def load_robot_yaml(path: str | Path) -> DHRobot:
    path = Path(path)
    with path.open("r", encoding="utf-8") as f:
        data = yaml.safe_load(f) or {}
    errors, warnings = _precheck(data)
    if errors:
        raise ValueError("; ".join(errors))
    source = str(data.get("source") or "dh")
    if source not in {"dh", "mdh"}:
        raise ValueError(f"unsupported robot source={source} (need dh|mdh)")
    convention = str(data.get("dh_convention") or ("mdh" if source == "mdh" else "standard"))
    if data.get("mdh"):
        rows = _rows_from_mdh(data["mdh"])
        convention = "mdh"
    else:
        rows = list(data["dh"])
    return DHRobot(
        name=str(data.get("name") or path.stem),
        joint_names=list(data["joint_names"]),
        q_min=np.asarray(data["q_min"], dtype=float),
        q_max=np.asarray(data["q_max"], dtype=float),
        dh_rows=rows,
        link_radius_approx=float(data.get("link_radius_approx", 0.04)),
        warnings=warnings,
        source=source,
        convention=convention,
    )