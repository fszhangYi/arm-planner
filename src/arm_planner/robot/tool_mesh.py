"""Tool / EOAT collision meshes (flange-fixed STL parts, closed-finger pose)."""

from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Optional, Sequence

import numpy as np

from arm_planner.paths_models import sensors_arm_models_dir
from arm_planner.robot.convex import convex_hull_vertices
from arm_planner.robot.mesh_io import TriangleMesh, load_stl, world_obb_from_local_aabb
from arm_planner.robot.pose_math import T_from_pose

# Closed-finger EFG-C65 collision parts (authored in flange / gripper_base frame).
DEFAULT_EFG_C65_MESHES = (
    "efg_c65_base.STL",
    "efg_c65_left_finger_base.STL",
    "efg_c65_right_finger_base.STL",
    "efg_c65_left_fingertip.STL",
    "efg_c65_right_fingertip.STL",
    "efg_c65_camera_bracket.STL",
    "efg_c65_camera_clamp.STL",
)


@dataclass
class ToolMeshGeom:
    name: str
    mesh: TriangleMesh
    T_flange_geom: np.ndarray
    center_local: np.ndarray
    half_local: np.ndarray
    convex_local: np.ndarray = field(default_factory=lambda: np.zeros((0, 3), dtype=float))
    fcl_model: Any = None

    def world_obb(self, T_world_flange: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        T = T_world_flange @ self.T_flange_geom
        return world_obb_from_local_aabb(T, self.center_local, self.half_local)

    def world_tf(self, T_world_flange: np.ndarray) -> np.ndarray:
        return T_world_flange @ self.T_flange_geom

    def world_convex(self, T_world_flange: np.ndarray) -> np.ndarray:
        from arm_planner.robot.convex import transform_points

        T = self.world_tf(T_world_flange)
        if self.convex_local.size == 0:
            c, h = self.center_local, self.half_local
            corners = np.array(
                [
                    [sx, sy, sz]
                    for sx in (c[0] - h[0], c[0] + h[0])
                    for sy in (c[1] - h[1], c[1] + h[1])
                    for sz in (c[2] - h[2], c[2] + h[2])
                ],
                dtype=float,
            )
            return transform_points(corners, T)
        return transform_points(self.convex_local, T)


@dataclass
class ToolMeshPack:
    geoms: list[ToolMeshGeom] = field(default_factory=list)
    warnings: list[str] = field(default_factory=list)
    root_dir: Optional[str] = None
    mesh_unit: str = "m"
    profile: str = ""

    @property
    def n_meshes(self) -> int:
        return len(self.geoms)

    def to_summary(self) -> dict[str, Any]:
        return {
            "n_meshes": self.n_meshes,
            "profile": self.profile,
            "root_dir": self.root_dir,
            "mesh_unit": self.mesh_unit,
            "files": [g.name for g in self.geoms],
            "warnings": list(self.warnings),
            "fcl": any(g.fcl_model is not None for g in self.geoms),
        }


def resolve_tool_mesh_dir() -> Path | None:
    root = sensors_arm_models_dir()
    if root is None:
        return None
    d = root / "cs66" / "meshes"
    return d if d.is_dir() else None


def default_mesh_paths_for_tool(name: str) -> list[str]:
    key = str(name or "").lower()
    if "efg" in key or "c65" in key or "cs66" in key or key in {"tool", ""}:
        return list(DEFAULT_EFG_C65_MESHES)
    return list(DEFAULT_EFG_C65_MESHES)


def _build_fcl(geom: ToolMeshGeom) -> None:
    try:
        from arm_planner.scene.fcl_backend import build_bvh, fcl_available

        if not fcl_available():
            return
        geom.fcl_model = build_bvh(geom.mesh.vertices, geom.mesh.triangles)
    except Exception:  # noqa: BLE001
        geom.fcl_model = None


def load_tool_mesh_pack(
    *,
    name: str = "cs66_efg_c65",
    mesh_paths: Optional[Sequence[str]] = None,
    mesh_unit: str = "m",
    mesh_dir: Optional[str | Path] = None,
) -> ToolMeshPack:
    """Load flange-frame tool STLs (closed fingers). Missing files become warnings."""
    scale = 0.001 if str(mesh_unit).lower() in {"mm", "millimeter", "millimetre"} else 1.0
    pack = ToolMeshPack(mesh_unit=mesh_unit, profile=str(name or "tool"))
    root = Path(mesh_dir) if mesh_dir else resolve_tool_mesh_dir()
    if root is None:
        pack.warnings.append("未找到 CS66 meshes 目录（SENSORS_ARM_MODELS / sensors-arm）")
        return pack
    pack.root_dir = str(root)

    names = [str(p) for p in (mesh_paths or default_mesh_paths_for_tool(name)) if str(p).strip()]
    if not names:
        names = list(DEFAULT_EFG_C65_MESHES)

    for rel in names:
        path = Path(rel)
        if not path.is_file():
            path = root / Path(rel).name
        if not path.is_file():
            pack.warnings.append(f"缺少工具 mesh: {rel}")
            continue
        try:
            mesh = load_stl(path, scale=scale)
        except Exception as exc:  # noqa: BLE001
            pack.warnings.append(f"加载失败 {path.name}: {exc}")
            continue
        center, half = mesh.local_aabb()
        geom = ToolMeshGeom(
            name=path.name,
            mesh=mesh,
            T_flange_geom=np.eye(4, dtype=float),
            center_local=center,
            half_local=half,
            convex_local=convex_hull_vertices(mesh.vertices),
        )
        _build_fcl(geom)
        pack.geoms.append(geom)

    if not pack.geoms:
        pack.warnings.append("工具 mesh 包为空；将回退 OBB")
    elif not any(g.fcl_model is not None for g in pack.geoms):
        pack.warnings.append("python-fcl 不可用；工具 mesh 使用凸包 GJK")
    return pack


def tool_mesh_world_obb_union(
    pack: ToolMeshPack, T_world_flange: np.ndarray
) -> tuple[np.ndarray, np.ndarray, np.ndarray] | None:
    """Axis-aligned world AABB of all tool meshes, returned as OBB with world axes."""
    if not pack.geoms:
        return None
    corners: list[np.ndarray] = []
    for g in pack.geoms:
        c, axes, h = g.world_obb(T_world_flange)
        # 8 corners of each OBB
        for sx in (-1.0, 1.0):
            for sy in (-1.0, 1.0):
                for sz in (-1.0, 1.0):
                    local = np.array([sx * h[0], sy * h[1], sz * h[2]])
                    corners.append(c + axes @ local)
    pts = np.asarray(corners, dtype=float)
    lo = pts.min(axis=0)
    hi = pts.max(axis=0)
    center = 0.5 * (lo + hi)
    half = 0.5 * (hi - lo)
    half = np.maximum(half, 1e-4)
    return center, np.eye(3, dtype=float), half
