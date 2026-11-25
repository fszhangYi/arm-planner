"""Incremental nearest-neighbor index for joint-space trees (exact L2)."""
from __future__ import annotations

from typing import Optional

import numpy as np


class NearestIndex:
    """
    Append-only buffer of configurations with O(1) amortized insert and
    vectorized exact nearest query. Same results as linear scan, faster for large trees.
    """

    def __init__(self, dof: int, capacity: int = 64) -> None:
        self.dof = int(dof)
        self._n = 0
        self._data = np.empty((max(8, int(capacity)), self.dof), dtype=float)
        self.nodes: list[np.ndarray] = []

    def __len__(self) -> int:
        return self._n

    def add(self, q: np.ndarray) -> int:
        q_a = np.asarray(q, dtype=float).reshape(-1)
        if q_a.size != self.dof:
            raise ValueError(f"q dof mismatch: {q_a.size} vs {self.dof}")
        if self._n >= self._data.shape[0]:
            grow = np.empty((self._data.shape[0] * 2, self.dof), dtype=float)
            grow[: self._n] = self._data[: self._n]
            self._data = grow
        self._data[self._n] = q_a
        self.nodes.append(self._data[self._n].copy())
        idx = self._n
        self._n += 1
        return idx

    def get(self, i: int) -> np.ndarray:
        return self._data[i]

    def nearest(self, q: np.ndarray) -> int:
        if self._n <= 0:
            raise RuntimeError("empty NearestIndex")
        if self._n == 1:
            return 0
        q_a = np.asarray(q, dtype=float).reshape(1, -1)
        # Exact L2 on the live prefix — no approximation.
        diff = self._data[: self._n] - q_a
        d2 = np.einsum("ij,ij->i", diff, diff)
        return int(np.argmin(d2))

    def as_list(self) -> list[np.ndarray]:
        return [self._data[i].copy() for i in range(self._n)]
