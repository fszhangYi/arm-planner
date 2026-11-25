"""Minimal STL loader and mesh AABB helpers (no trimesh dependency)."""
from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

import numpy as np


@dataclass
class TriangleMesh:
    """Triangle mesh in a local frame."""

    vertices: np.ndarray  # (N, 3)
    triangles: np.ndarray  # (M, 3) int indices
    path: str = ""

    @property
    def n_vertices(self) -> int:
        return int(self.vertices.shape[0])

    @property
    def n_triangles(self) -> int:
        return int(self.triangles.shape[0])

    def local_aabb(self) -> tuple[np.ndarray, np.ndarray]:
        """Return (center, half_extents) of axis-aligned bbox in local frame."""
        if self.vertices.size == 0:
            return np.zeros(3), np.full(3, 1e-4)
        lo = self.vertices.min(axis=0)
        hi = self.vertices.max(axis=0)
        center = 0.5 * (lo + hi)
        half = 0.5 * (hi - lo)
        half = np.maximum(half, 1e-4)
        return center.astype(float), half.astype(float)

    def scaled(self, scale: float) -> "TriangleMesh":
        if abs(scale - 1.0) < 1e-15:
            return self
        return TriangleMesh(
            vertices=self.vertices * float(scale),
            triangles=self.triangles.copy(),
            path=self.path,
        )


def load_stl(path: str | Path, *, scale: float = 1.0) -> TriangleMesh:
    """Load binary or ASCII STL into a TriangleMesh."""
    p = Path(path)
    data = p.read_bytes()
    mesh = _parse_stl_bytes(data, path=str(p))
    return mesh.scaled(scale)


def _parse_stl_bytes(data: bytes, *, path: str = "") -> TriangleMesh:
    if len(data) < 84:
        raise ValueError(f"STL too small: {path}")
    # ASCII STL starts with "solid" but some binary files also have that header.
    # Prefer binary if triangle count matches file size.
    n_tri_bin = int.from_bytes(data[80:84], byteorder="little", signed=False)
    bin_size = 84 + n_tri_bin * 50
    if bin_size == len(data) or (n_tri_bin > 0 and abs(bin_size - len(data)) <= 2):
        return _parse_stl_binary(data, n_tri_bin, path=path)
    head = data[:80].lstrip().lower()
    if head.startswith(b"solid"):
        try:
            return _parse_stl_ascii(data.decode("utf-8", errors="ignore"), path=path)
        except Exception:
            # Fall back to binary if ASCII parse fails.
            return _parse_stl_binary(data, n_tri_bin, path=path)
    return _parse_stl_binary(data, n_tri_bin, path=path)


def _parse_stl_binary(data: bytes, n_tri: int, *, path: str = "") -> TriangleMesh:
    if n_tri <= 0:
        raise ValueError(f"invalid binary STL triangle count: {path}")
    need = 84 + n_tri * 50
    if len(data) < need:
        raise ValueError(f"truncated binary STL: {path}")
    # Each triangle: normal(3f) + 3*vertex(3f) + attr(uint16) = 50 bytes
    dtype = np.dtype(
        {
            "names": ["n", "v0", "v1", "v2", "attr"],
            "formats": [("<f4", 3), ("<f4", 3), ("<f4", 3), ("<f4", 3), "<u2"],
        }
    )
    arr = np.frombuffer(data, dtype=dtype, count=n_tri, offset=84)
    raw = np.vstack([arr["v0"], arr["v1"], arr["v2"]]).astype(float)  # (3M, 3)
    # Deduplicate vertices for AABB / optional narrowphase.
    rounded = np.round(raw, 6)
    # view rows as void for unique
    uniq, inv = np.unique(rounded.view([("", rounded.dtype)] * 3), return_inverse=True)
    vertices = uniq.view(rounded.dtype).reshape(-1, 3).astype(float)
    triangles = inv.reshape(n_tri, 3).astype(np.int32)
    return TriangleMesh(vertices=vertices, triangles=triangles, path=path)


def _parse_stl_ascii(text: str, *, path: str = "") -> TriangleMesh:
    verts: list[list[float]] = []
    tris: list[list[int]] = []
    index: dict[tuple[float, float, float], int] = {}
    face: list[int] = []
    for line in text.splitlines():
        parts = line.strip().split()
        if len(parts) >= 4 and parts[0] == "vertex":
            x, y, z = float(parts[1]), float(parts[2]), float(parts[3])
            key = (round(x, 6), round(y, 6), round(z, 6))
            if key not in index:
                index[key] = len(verts)
                verts.append([x, y, z])
            face.append(index[key])
            if len(face) == 3:
                tris.append(face)
                face = []
    if not tris:
        raise ValueError(f"no triangles in ASCII STL: {path}")
    return TriangleMesh(
        vertices=np.asarray(verts, dtype=float),
        triangles=np.asarray(tris, dtype=np.int32),
        path=path,
    )


def world_obb_from_local_aabb(
    T_world_link: np.ndarray, center_local: np.ndarray, half_local: np.ndarray
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Map link-local AABB to world OBB (center, axes 3x3, half)."""
    R = T_world_link[:3, :3]
    t = T_world_link[:3, 3]
    center = R @ np.asarray(center_local, dtype=float) + t
    axes = R.copy()
    half = np.maximum(np.asarray(half_local, dtype=float), 1e-4)
    return center, axes, half
