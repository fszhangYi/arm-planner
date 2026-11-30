"""Parse URDF collision meshes and attach link-frame geometry packs."""
from __future__ import annotations

import re
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Optional

import numpy as np

from arm_planner.robot.convex import convex_hull_vertices, transform_points
from arm_planner.robot.mesh_io import TriangleMesh, load_stl, world_obb_from_local_aabb
from arm_planner.robot.pose_math import T_from_pose


@dataclass
class LinkCollisionMesh:
    """One collision mesh attached to a named link (local frame)."""

    link_name: str
    mesh: TriangleMesh
    # origin of collision geometry in link frame
    T_link_geom: np.ndarray
    center_local: np.ndarray
    half_local: np.ndarray
    convex_local: np.ndarray = field(default_factory=lambda: np.zeros((0, 3), dtype=float))

    def world_obb(self, T_world_link: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        T = T_world_link @ self.T_link_geom
        return world_obb_from_local_aabb(T, self.center_local, self.half_local)

    def world_convex(self, T_world_link: np.ndarray) -> np.ndarray:
        T = T_world_link @ self.T_link_geom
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
class RobotCollisionPack:
    """Collision meshes keyed by URDF link name + ordered arm-chain mapping."""

    root_dir: Path
    by_link: dict[str, list[LinkCollisionMesh]] = field(default_factory=dict)
    # Ordered frames matching DHRobot.fk(): [base, link1, ... linkN]
    chain_link_names: list[str] = field(default_factory=list)
    warnings: list[str] = field(default_factory=list)
    mesh_unit: str = "m"
    scale: float = 1.0
    fcl_models: Any = None  # optional FclRobotModels

    @property
    def n_meshes(self) -> int:
        return sum(len(v) for v in self.by_link.values())

    def meshes_for_frame(self, frame_index: int) -> list[LinkCollisionMesh]:
        if frame_index < 0 or frame_index >= len(self.chain_link_names):
            return []
        name = self.chain_link_names[frame_index]
        return self.by_link.get(name, [])


def _parse_origin(elem: Optional[ET.Element]) -> np.ndarray:
    if elem is None:
        return np.eye(4, dtype=float)
    xyz = [0.0, 0.0, 0.0]
    rpy = [0.0, 0.0, 0.0]
    if elem.get("xyz"):
        xyz = [float(x) for x in elem.get("xyz", "0 0 0").split()]
    if elem.get("rpy"):
        rpy = [float(x) for x in elem.get("rpy", "0 0 0").split()]
    while len(xyz) < 3:
        xyz.append(0.0)
    while len(rpy) < 3:
        rpy.append(0.0)
    return T_from_pose(xyz[:3], rpy[:3])


def _resolve_mesh_path(filename: str, urdf_dir: Path) -> Path:
    # package://name/... → strip to relative under urdf dir / meshes
    fn = filename.strip()
    if fn.startswith("package://"):
        # package://pkg/path → path after first /
        rest = fn.split("://", 1)[-1]
        parts = rest.split("/", 1)
        fn = parts[1] if len(parts) > 1 else parts[0]
    p = Path(fn)
    if p.is_file():
        return p
    cand = urdf_dir / fn
    if cand.is_file():
        return cand
    cand2 = urdf_dir / "meshes" / Path(fn).name
    if cand2.is_file():
        return cand2
    return cand


def parse_urdf_collision_meshes(
    urdf_path: str | Path,
    *,
    mesh_unit: str = "m",
    chain_link_names: list[str] | None = None,
    link_allowlist: set[str] | None = None,
) -> RobotCollisionPack:
    """
    Load collision meshes from a URDF.

    ``chain_link_names`` maps FK frame index → URDF link name.
    Default for 6-DOF: base_link, link1..link6.
    """
    path = Path(urdf_path)
    if not path.is_file():
        raise FileNotFoundError(str(path))
    urdf_dir = path.parent
    scale = 0.001 if str(mesh_unit).lower() in {"mm", "millimeter", "millimetre"} else 1.0

    tree = ET.parse(path)
    root = tree.getroot()
    pack = RobotCollisionPack(root_dir=urdf_dir, mesh_unit=mesh_unit, scale=scale)

    allow_lower = (
        {str(n).lower() for n in link_allowlist} if link_allowlist is not None else None
    )

    for link in root.findall("link"):
        name = link.get("name") or ""
        if allow_lower is not None and name.lower() not in allow_lower:
            continue
        for coll in link.findall("collision"):
            geom = coll.find("geometry")
            if geom is None:
                continue
            mesh_el = geom.find("mesh")
            if mesh_el is None:
                # Primitive box/cylinder/sphere → synthesize AABB as degenerate mesh bbox
                box = geom.find("box")
                if box is not None:
                    size = [float(x) for x in (box.get("size") or "0.01 0.01 0.01").split()]
                    while len(size) < 3:
                        size.append(0.01)
                    half = 0.5 * np.asarray(size[:3], dtype=float) * scale
                    T = _parse_origin(coll.find("origin"))
                    # empty mesh; only AABB used
                    empty = TriangleMesh(
                        vertices=np.array(
                            [
                                [-half[0], -half[1], -half[2]],
                                [half[0], half[1], half[2]],
                            ],
                            dtype=float,
                        ),
                        triangles=np.zeros((0, 3), dtype=np.int32),
                        path=f"box:{name}",
                    )
                    half = np.maximum(half, 1e-4)
                    box_corners = np.array(
                        [
                            [sx, sy, sz]
                            for sx in (-half[0], half[0])
                            for sy in (-half[1], half[1])
                            for sz in (-half[2], half[2])
                        ],
                        dtype=float,
                    )
                    pack.by_link.setdefault(name, []).append(
                        LinkCollisionMesh(
                            link_name=name,
                            mesh=empty,
                            T_link_geom=T,
                            center_local=np.zeros(3),
                            half_local=half,
                            convex_local=box_corners,
                        )
                    )
                continue
            filename = mesh_el.get("filename") or ""
            mesh_path = _resolve_mesh_path(filename, urdf_dir)
            if not mesh_path.is_file():
                pack.warnings.append(f"missing collision mesh for {name}: {filename}")
                continue
            try:
                mesh = load_stl(mesh_path, scale=scale)
            except Exception as exc:  # noqa: BLE001
                pack.warnings.append(f"failed to load {mesh_path.name}: {exc}")
                continue
            T = _parse_origin(coll.find("origin"))
            # Apply geom scale attribute if present
            ms = mesh_el.get("scale")
            if ms:
                sx = [float(x) for x in ms.split()]
                if len(sx) == 1:
                    mesh = mesh.scaled(sx[0])
                elif len(sx) >= 3:
                    mesh = TriangleMesh(
                        vertices=mesh.vertices * np.asarray(sx[:3], dtype=float),
                        triangles=mesh.triangles,
                        path=mesh.path,
                    )
            center, half = mesh.local_aabb()
            pack.by_link.setdefault(name, []).append(
                LinkCollisionMesh(
                    link_name=name,
                    mesh=mesh,
                    T_link_geom=T,
                    center_local=center,
                    half_local=half,
                    convex_local=convex_hull_vertices(mesh.vertices),
                )
            )

    key_map = {k.lower(): k for k in pack.by_link}
    if chain_link_names is None:
        # Prefer standard serial names if present (case-insensitive: Link1 vs link1)
        default = ["base_link"] + [f"link{i}" for i in range(1, 7)]
        chain_link_names = [key_map[n.lower()] for n in default if n.lower() in key_map]
        if not chain_link_names:
            chain_link_names = list(pack.by_link.keys())
    else:
        # Remap requested names onto actual URDF link keys (case-insensitive).
        chain_link_names = [
            key_map.get(str(n).lower(), str(n)) for n in chain_link_names
        ]
    pack.chain_link_names = list(chain_link_names)
    # Optional FCL BVH cache (true triangle narrowphase).
    try:
        from arm_planner.scene.fcl_backend import build_robot_fcl_models, fcl_available

        if fcl_available():
            pack.fcl_models = build_robot_fcl_models(pack)
            if pack.fcl_models is not None:
                pack.warnings.append(
                    f"fcl BVH ready: {len(pack.fcl_models.links)} link geometries"
                )
            else:
                pack.warnings.append("fcl available but BVH build empty")
        else:
            pack.warnings.append("python-fcl not installed; mesh mode uses convex GJK")
    except Exception as exc:  # noqa: BLE001
        pack.warnings.append(f"fcl init skipped: {exc}")
    return pack


def guess_cs66_urdf() -> Path | None:
    from arm_planner.paths_models import models_mount_dir, resolve_cs66_models_dir

    d = resolve_cs66_models_dir()
    if d is not None:
        p = d / "cs66.urdf"
        if p.is_file():
            return p
    root = models_mount_dir()
    if root is not None:
        p = root / "cs66" / "cs66.urdf"
        if p.is_file():
            return p
    return None


def guess_ec616_urdf() -> Path | None:
    from arm_planner.paths_models import models_mount_dir, resolve_ec616_models_dir

    for root in (resolve_ec616_models_dir(), models_mount_dir()):
        if root is None:
            continue
        # resolve_ec616_models_dir already points at …/ec616
        p = root / "ec616.urdf" if root.name == "ec616" else root / "ec616" / "ec616.urdf"
        if p.is_file():
            return p
    return None


def default_arm_chain_names(dof: int) -> list[str]:
    return ["base_link"] + [f"link{i}" for i in range(1, dof + 1)]
