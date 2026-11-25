"""Optional python-fcl triangle-mesh collision backend."""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any, Optional

import numpy as np

_HAS_FCL = False
try:
    import fcl  # type: ignore

    _HAS_FCL = True
except Exception:  # noqa: BLE001
    fcl = None  # type: ignore


def fcl_available() -> bool:
    return bool(_HAS_FCL)


@dataclass
class FclMeshGeom:
    link_name: str
    model: Any
    T_link_geom: np.ndarray


@dataclass
class FclRobotModels:
    links: list[FclMeshGeom] = field(default_factory=list)
    # frame_index -> list of indices into links (aligned with chain)
    by_frame: list[list[int]] = field(default_factory=list)


def build_bvh(vertices: np.ndarray, triangles: np.ndarray) -> Any:
    if not _HAS_FCL:
        raise RuntimeError("python-fcl not installed")
    v = np.ascontiguousarray(vertices, dtype=np.float64)
    t = np.ascontiguousarray(triangles, dtype=np.int32)
    if t.size == 0:
        # Synthesize a tetra from AABB corners for empty triangle sets
        lo = v.min(axis=0) if v.shape[0] else np.zeros(3)
        hi = v.max(axis=0) if v.shape[0] else np.ones(3) * 1e-3
        v = np.array(
            [
                lo,
                [hi[0], lo[1], lo[2]],
                [lo[0], hi[1], lo[2]],
                [lo[0], lo[1], hi[2]],
            ],
            dtype=np.float64,
        )
        t = np.array([[0, 1, 2], [0, 1, 3], [0, 2, 3], [1, 2, 3]], dtype=np.int32)
    model = fcl.BVHModel()
    model.beginModel(v.shape[0], t.shape[0])
    model.addSubModel(v, t)
    model.endModel()
    return model


def build_robot_fcl_models(pack: Any) -> Optional[FclRobotModels]:
    if not _HAS_FCL or pack is None:
        return None
    out = FclRobotModels()
    for name in pack.chain_link_names:
        idxs: list[int] = []
        for geom in pack.by_link.get(name, []):
            try:
                model = build_bvh(geom.mesh.vertices, geom.mesh.triangles)
            except Exception:
                continue
            idxs.append(len(out.links))
            out.links.append(
                FclMeshGeom(link_name=name, model=model, T_link_geom=geom.T_link_geom.copy())
            )
        out.by_frame.append(idxs)
    return out if out.links else None


def _tf(T: np.ndarray) -> Any:
    R = np.ascontiguousarray(T[:3, :3], dtype=np.float64)
    t = np.ascontiguousarray(T[:3, 3], dtype=np.float64)
    return fcl.Transform(R, t)


def collide_mesh_mesh(model_a: Any, T_a: np.ndarray, model_b: Any, T_b: np.ndarray) -> bool:
    if not _HAS_FCL:
        return False
    oa = fcl.CollisionObject(model_a, _tf(T_a))
    ob = fcl.CollisionObject(model_b, _tf(T_b))
    req = fcl.CollisionRequest()
    res = fcl.CollisionResult()
    fcl.collide(oa, ob, req, res)
    return bool(res.is_collision)


def collide_mesh_aabb(
    model: Any, T_mesh: np.ndarray, box_center: np.ndarray, box_size: np.ndarray
) -> bool:
    if not _HAS_FCL:
        return False
    size = np.asarray(box_size, dtype=float).reshape(3)
    # fcl.Box takes full side lengths
    box = fcl.Box(float(size[0]), float(size[1]), float(size[2]))
    T_box = np.eye(4, dtype=float)
    T_box[:3, 3] = np.asarray(box_center, dtype=float)
    oa = fcl.CollisionObject(model, _tf(T_mesh))
    ob = fcl.CollisionObject(box, _tf(T_box))
    req = fcl.CollisionRequest()
    res = fcl.CollisionResult()
    fcl.collide(oa, ob, req, res)
    return bool(res.is_collision)


def collide_mesh_sphere(
    model: Any, T_mesh: np.ndarray, center: np.ndarray, radius: float
) -> bool:
    if not _HAS_FCL:
        return False
    sph = fcl.Sphere(float(radius))
    T_s = np.eye(4, dtype=float)
    T_s[:3, 3] = np.asarray(center, dtype=float)
    oa = fcl.CollisionObject(model, _tf(T_mesh))
    ob = fcl.CollisionObject(sph, _tf(T_s))
    req = fcl.CollisionRequest()
    res = fcl.CollisionResult()
    fcl.collide(oa, ob, req, res)
    return bool(res.is_collision)
