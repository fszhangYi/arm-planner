"""GJK intersection for convex polytopes (vertex sets) in 3D."""
from __future__ import annotations

import numpy as np


def _support(vertices: np.ndarray, direction: np.ndarray) -> np.ndarray:
    d = np.asarray(direction, dtype=float).reshape(3)
    n = float(np.linalg.norm(d))
    if n < 1e-15:
        d = np.array([1.0, 0.0, 0.0])
    else:
        d = d / n
    return vertices[int(np.argmax(vertices @ d))]


def _support_diff(a: np.ndarray, b: np.ndarray, direction: np.ndarray) -> np.ndarray:
    return _support(a, direction) - _support(b, -direction)


def gjk_intersect(verts_a: np.ndarray, verts_b: np.ndarray, *, max_iter: int = 64) -> bool:
    """
    Return True if convex hulls of verts_a and verts_b intersect (including touching).

    Classic GJK; sufficient for collision queries (no penetration depth).
    """
    a = np.asarray(verts_a, dtype=float).reshape(-1, 3)
    b = np.asarray(verts_b, dtype=float).reshape(-1, 3)
    if a.size == 0 or b.size == 0:
        return False

    direction = np.mean(a, axis=0) - np.mean(b, axis=0)
    if float(np.linalg.norm(direction)) < 1e-12:
        direction = np.array([1.0, 0.0, 0.0])

    simplex: list[np.ndarray] = [_support_diff(a, b, direction)]
    direction = -simplex[0]

    for _ in range(max_iter):
        if float(np.linalg.norm(direction)) < 1e-15:
            return True
        new_pt = _support_diff(a, b, direction)
        if float(np.dot(new_pt, direction)) < 0.0:
            return False
        simplex.append(new_pt)
        contains, direction = _do_simplex(simplex)
        if contains:
            return True
        # keep simplex list mutated by _do_simplex via rewrite
        if direction is None:
            return True
    return False


def _do_simplex(simplex: list[np.ndarray]) -> tuple[bool, np.ndarray | None]:
    """Update simplex in-place; return (contains_origin, new_direction)."""
    if len(simplex) == 2:
        return _line(simplex)
    if len(simplex) == 3:
        return _triangle(simplex)
    if len(simplex) >= 4:
        return _tetrahedron(simplex)
    # single point
    return False, -simplex[0]


def _line(simplex: list[np.ndarray]) -> tuple[bool, np.ndarray]:
    b, a = simplex[0], simplex[1]
    ab = b - a
    ao = -a
    if float(np.dot(ab, ao)) > 0.0:
        direction = np.cross(np.cross(ab, ao), ab)
        if float(np.linalg.norm(direction)) < 1e-15:
            return True, None
        return False, direction
    simplex[:] = [a]
    return False, ao


def _triangle(simplex: list[np.ndarray]) -> tuple[bool, np.ndarray]:
    c, b, a = simplex[0], simplex[1], simplex[2]
    ab = b - a
    ac = c - a
    ao = -a
    abc = np.cross(ab, ac)

    if float(np.dot(np.cross(abc, ac), ao)) > 0.0:
        if float(np.dot(ac, ao)) > 0.0:
            simplex[:] = [c, a]
            direction = np.cross(np.cross(ac, ao), ac)
            return False, direction
        simplex[:] = [b, a]
        return _line(simplex)

    if float(np.dot(np.cross(ab, abc), ao)) > 0.0:
        simplex[:] = [b, a]
        return _line(simplex)

    if float(np.dot(abc, ao)) > 0.0:
        return False, abc
    simplex[:] = [b, c, a]
    return False, -abc


def _tetrahedron(simplex: list[np.ndarray]) -> tuple[bool, np.ndarray | None]:
    d, c, b, a = simplex[-4], simplex[-3], simplex[-2], simplex[-1]
    ab = b - a
    ac = c - a
    ad = d - a
    ao = -a
    abc = np.cross(ab, ac)
    acd = np.cross(ac, ad)
    adb = np.cross(ad, ab)

    if float(np.dot(abc, ao)) > 0.0:
        simplex[:] = [c, b, a]
        return _triangle(simplex)
    if float(np.dot(acd, ao)) > 0.0:
        simplex[:] = [d, c, a]
        return _triangle(simplex)
    if float(np.dot(adb, ao)) > 0.0:
        simplex[:] = [b, d, a]
        return _triangle(simplex)
    return True, None
