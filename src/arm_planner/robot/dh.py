from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Optional

import numpy as np
import yaml

from arm_planner.types import Pose, RobotSummary, ToolCollision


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
    tool: ToolCollision = field(default_factory=ToolCollision)
    # Optional URDF-derived collision meshes (link-frame AABBs from real STL).
    collision_pack: Any = None
    # Optional EOAT / gripper meshes in flange frame (closed pose).
    tool_mesh_pack: Any = None
    mesh_unit: str = "m"
    urdf_path: str | None = None
    # Optional URDF chain / GUI viz (from robot.yaml viz: / urdf_link_names)
    urdf_link_names: list[str] | None = None
    viz_urdf: str | None = None
    viz_joint_names: list[str] | None = None
    viz_joint_offset_rad: list[float] | None = None
    viz_joint_signs: list[float] | None = None
    viz_mirror_y: bool = False

    @property
    def dof(self) -> int:
        return len(self.joint_names)

    @property
    def has_collision_geometry(self) -> bool:
        pack = self.collision_pack
        return pack is not None and getattr(pack, "n_meshes", 0) > 0

    def summary(self) -> RobotSummary:
        return RobotSummary(
            name=self.name,
            dof=self.dof,
            joint_names=list(self.joint_names),
            q_min=self.q_min.tolist(),
            q_max=self.q_max.tolist(),
            source="dh" if self.convention == "standard" else "dh",
            has_collision_geometry=self.has_collision_geometry,
            warnings=list(self.warnings),
            tool=self.tool_dict(),
        )

    def attach_urdf_collision(
        self,
        urdf_path: str | Path | None = None,
        *,
        mesh_unit: str | None = None,
        include_gripper: bool = False,
    ) -> bool:
        """Load collision STL from URDF into ``collision_pack``. Returns True on success."""
        from arm_planner.robot.urdf_collision import (
            default_arm_chain_names,
            guess_cs66_urdf,
            guess_ec616_urdf,
            parse_urdf_collision_meshes,
        )

        path = Path(urdf_path) if urdf_path else None
        if path is None or not path.is_file():
            # Builtin CS66 / EC616 — temporary models must pass urdf_path explicitly.
            key = self.name.lower()
            if "ec616" in key:
                path = guess_ec616_urdf()
            elif "cs66" in key:
                path = guess_cs66_urdf()
            else:
                path = None
        if path is None or not path.is_file():
            self.warnings.append("urdf collision: no URDF path available")
            return False
        unit = mesh_unit or self.mesh_unit or "m"
        chain = list(self.urdf_link_names) if self.urdf_link_names else default_arm_chain_names(self.dof)
        allow = set(chain)
        if include_gripper:
            allow |= {
                "ft_kwr75_link",
                "gripper_centor_link",
                "gripper_base_link",
                "left_finger_link",
                "right_finger_link",
            }
        try:
            pack = parse_urdf_collision_meshes(
                path,
                mesh_unit=unit,
                chain_link_names=chain,
                link_allowlist=None if include_gripper else allow,
            )
        except Exception as exc:  # noqa: BLE001
            self.warnings.append(f"urdf collision load failed: {exc}")
            return False
        self.collision_pack = pack
        self.urdf_path = str(path)
        self.warnings = [w for w in self.warnings if "no mesh collision" not in w]
        self.warnings.extend(pack.warnings)
        if pack.n_meshes <= 0:
            self.warnings.append("urdf collision: zero meshes loaded")
            return False
        self.warnings.append(
            f"urdf collision ready: {pack.n_meshes} meshes / chain={pack.chain_link_names}"
        )
        return True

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

    def set_tool(self, data: dict[str, Any] | None) -> ToolCollision:
        self.tool = tool_from_dict(data)
        self.refresh_tool_meshes()
        return self.tool

    def refresh_tool_meshes(self) -> None:
        """Load / clear flange-frame tool STLs according to tool.use_mesh."""
        self.tool_mesh_pack = None
        if not self.tool.enabled or not self.tool.use_mesh:
            return
        from arm_planner.robot.tool_mesh import load_tool_mesh_pack

        pack = load_tool_mesh_pack(
            name=self.tool.name,
            mesh_paths=self.tool.mesh_paths,
            mesh_unit=self.tool.mesh_unit or self.mesh_unit or "m",
        )
        self.tool_mesh_pack = pack
        for w in pack.warnings:
            tag = f"tool_mesh: {w}"
            if tag not in self.warnings:
                self.warnings.append(tag)

    def tool_dict(self) -> dict[str, Any]:
        out = self.tool.to_dict()
        pack = self.tool_mesh_pack
        out["mesh_ready"] = bool(
            self.tool.use_mesh and pack is not None and getattr(pack, "n_meshes", 0) > 0
        )
        out["mesh_summary"] = pack.to_summary() if pack is not None else None
        return out

    def _flange_T(self, q: np.ndarray) -> np.ndarray:
        return self.endeffector(q)

    def _tool_T(self, q: np.ndarray) -> np.ndarray | None:
        """OBB envelope frame = flange × tool.pose (pose is envelope center)."""
        if not self.tool.enabled:
            return None
        from arm_planner.robot.pose_math import T_from_pose

        T_ee = self._flange_T(q)
        return T_ee @ T_from_pose(self.tool.pose.xyz, self.tool.pose.rpy)

    def tool_uses_mesh(self) -> bool:
        pack = self.tool_mesh_pack
        return bool(
            self.tool.enabled
            and self.tool.use_mesh
            and pack is not None
            and getattr(pack, "n_meshes", 0) > 0
        )

    def tool_obb(
        self, q: np.ndarray
    ) -> tuple[np.ndarray, np.ndarray, np.ndarray] | None:
        """World-frame oriented box for tool: (center, axes 3x3, half-extents).

        OBB envelope path (use_mesh off, or mesh missing). Mesh mode uses
        per-part STLs in ``tool_mesh_pack`` instead.
        """
        T_tool = self._tool_T(q)
        if T_tool is None:
            return None
        center = T_tool[:3, 3].copy()
        axes = T_tool[:3, :3].copy()
        if self.tool.size is not None:
            half = 0.5 * np.abs(np.asarray(self.tool.size, dtype=float).reshape(3))
        else:
            rad = float(self.tool.radius if self.tool.radius is not None else 0.05)
            half = np.array([rad, rad, rad], dtype=float)
        half = np.maximum(half, 1e-4)
        return center, axes, half

    def tool_spheres(self, q: np.ndarray) -> list[tuple[np.ndarray, float]]:
        """Legacy sphere samples (viz fallback only). Prefer ``tool_obb`` for collision."""
        obb = self.tool_obb(q)
        if obb is None:
            return []
        center, _axes, half = obb
        # Circumscribed sphere — only for coarse fallback display, not primary collision.
        rad = float(np.linalg.norm(half))
        return [(center.copy(), max(rad, 1e-4))]

    def tool_viz(self, q: np.ndarray) -> dict[str, Any] | None:
        """Tool collision viz: OBB envelope, or flange-frame STL list for mesh mode."""
        if not self.tool.enabled:
            return None
        use_mesh = self.tool_uses_mesh()
        if use_mesh:
            T = self._flange_T(q)
            axes = T[:3, :3]
            xyz = T[:3, 3]
            meshes: list[dict[str, Any]] = []
            for g in getattr(self.tool_mesh_pack, "geoms", []) or []:
                name = str(getattr(g, "name", "") or "")
                if not name:
                    continue
                url = getattr(g, "public_url", None)
                if not url:
                    # Builtin CS66 EFG parts only as last-resort relative URL.
                    url = f"/models/cs66/meshes/{name}"
                meshes.append({"file": name, "url": url})
            if meshes:
                return {
                    "enabled": True,
                    "shape": "meshes",
                    "mode": "mesh",
                    "xyz": [float(v) for v in xyz.tolist()],
                    "R": [[float(axes[i, j]) for j in range(3)] for i in range(3)],
                    "meshes": meshes,
                    "n_meshes": len(meshes),
                    "p0": None,
                    "p1": None,
                }
            # Mesh flag on but pack empty → fall through to OBB so UI still shows something.
        obb = self.tool_obb(q)
        if obb is None:
            return None
        center, axes, half = obb
        size = (2.0 * half).tolist()
        return {
            "enabled": True,
            "shape": "box",
            "mode": "obb",
            "xyz": [float(v) for v in center.tolist()],
            "size": [float(v) for v in size],
            "R": [[float(axes[i, j]) for j in range(3)] for i in range(3)],
            "radius": float(np.linalg.norm(half)),
            "height": float(size[2]),
            "p0": None,
            "p1": None,
            "n_meshes": 0,
        }

    def approx_link_spheres(self, q: np.ndarray) -> list[tuple[np.ndarray, float]]:
        """Legacy mid-link spheres (compat). Collision uses capsules via CollisionChecker."""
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


def tool_from_dict(data: dict[str, Any] | None) -> ToolCollision:
    if not data:
        return ToolCollision(enabled=False)
    pose_data = data.get("pose") or {}
    xyz = [float(x) for x in (pose_data.get("xyz") or [0.0, 0.0, 0.08])]
    rpy = [float(x) for x in (pose_data.get("rpy") or [0.0, 0.0, 0.0])]
    typ = str(data.get("type") or "sphere")
    if typ not in {"sphere", "aabb", "mesh"}:
        typ = "sphere"
    size = data.get("size")
    mesh_paths = data.get("mesh_paths")
    paths: list[str] | None = None
    if isinstance(mesh_paths, (list, tuple)) and mesh_paths:
        paths = [str(p) for p in mesh_paths if str(p).strip()]
    # type=mesh implies use_mesh; explicit use_mesh wins.
    use_mesh = bool(data.get("use_mesh", False)) or typ == "mesh"
    if use_mesh and typ == "mesh":
        # Keep aabb as envelope fallback metadata when size present.
        typ = "aabb" if size is not None else "aabb"
    return ToolCollision(
        enabled=bool(data.get("enabled", False)),
        type=typ,  # type: ignore[arg-type]
        pose=Pose(xyz=xyz, rpy=rpy),
        radius=float(data["radius"]) if data.get("radius") is not None else 0.05,
        size=[float(x) for x in size] if size is not None else [0.08, 0.08, 0.08],
        name=str(data.get("name") or "tool"),
        use_mesh=use_mesh,
        mesh_paths=paths,
        mesh_unit=str(data.get("mesh_unit") or "m"),
    )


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


def _resolve_robot_asset_path(raw: str | Path | None, *, base_dir: Path) -> Optional[str]:
    """Absolutize mesh/URDF paths relative to the robot.yaml directory when needed."""
    if raw is None:
        return None
    s = str(raw).strip()
    if not s:
        return None
    # Public/session URLs stay as-is.
    if s.startswith("/api/") or s.startswith("/models/") or "://" in s:
        return s
    p = Path(s)
    if not p.is_absolute():
        p = (base_dir / p).resolve()
    else:
        p = p.resolve()
    return str(p)


def load_robot_yaml(path: str | Path) -> DHRobot:
    path = Path(path)
    base_dir = path.resolve().parent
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
    viz = data.get("viz") if isinstance(data.get("viz"), dict) else {}
    link_names = data.get("urdf_link_names")
    tool_raw = data.get("tool")
    if isinstance(tool_raw, dict) and isinstance(tool_raw.get("mesh_paths"), list):
        tool_raw = dict(tool_raw)
        tool_raw["mesh_paths"] = [
            _resolve_robot_asset_path(p, base_dir=base_dir) or str(p)
            for p in tool_raw["mesh_paths"]
            if str(p).strip()
        ]
    urdf_resolved = _resolve_robot_asset_path(data.get("urdf_path"), base_dir=base_dir)
    viz_urdf_resolved = _resolve_robot_asset_path(viz.get("urdf"), base_dir=base_dir) if viz else None
    robot = DHRobot(
        name=str(data.get("name") or path.stem),
        joint_names=list(data["joint_names"]),
        q_min=np.asarray(data["q_min"], dtype=float),
        q_max=np.asarray(data["q_max"], dtype=float),
        dh_rows=rows,
        link_radius_approx=float(data.get("link_radius_approx", 0.04)),
        warnings=warnings,
        source=source,
        convention=convention,
        tool=tool_from_dict(tool_raw if isinstance(tool_raw, dict) else data.get("tool")),
        mesh_unit=str(data.get("mesh_unit") or "m"),
        urdf_path=urdf_resolved,
        urdf_link_names=[str(x) for x in link_names] if isinstance(link_names, list) else None,
        viz_urdf=viz_urdf_resolved,
        viz_joint_names=(
            [str(x) for x in viz["joint_names"]]
            if isinstance(viz.get("joint_names"), list)
            else None
        ),
        viz_joint_offset_rad=(
            [float(x) for x in viz["joint_offset_rad"]]
            if isinstance(viz.get("joint_offset_rad"), list)
            else None
        ),
        viz_joint_signs=(
            [float(x) for x in viz["joint_signs"]]
            if isinstance(viz.get("joint_signs"), list)
            else None
        ),
        viz_mirror_y=bool(viz.get("mirror_y", False)),
    )
    # Auto-attach: explicit urdf_path, or builtin CS66 / EC616 fixed models.
    auto = bool(data.get("auto_load_collision_mesh", True))
    name_l = robot.name.lower()
    if auto and (
        robot.urdf_path or "cs66" in name_l or "ec616" in name_l
    ):
        robot.attach_urdf_collision(robot.urdf_path, mesh_unit=robot.mesh_unit)
    robot.refresh_tool_meshes()
    return robot