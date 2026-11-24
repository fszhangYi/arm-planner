from __future__ import annotations

from typing import Sequence

import numpy as np

from arm_planner.scene.collision import CollisionChecker


def sample_uniform(q_min: np.ndarray, q_max: np.ndarray, rng: np.random.Generator) -> np.ndarray:
    return rng.uniform(q_min, q_max)


def steer(q_from: np.ndarray, q_to: np.ndarray, step: float) -> np.ndarray:
    delta = q_to - q_from
    dist = float(np.linalg.norm(delta))
    if dist <= step or dist < 1e-12:
        return q_to.copy()
    return q_from + delta * (step / dist)


def nearest(nodes: Sequence[np.ndarray], q: np.ndarray) -> int:
    best_i = 0
    best_d = float("inf")
    for i, n in enumerate(nodes):
        d = float(np.linalg.norm(n - q))
        if d < best_d:
            best_d = d
            best_i = i
    return best_i


def goal_sampled(
    goal: np.ndarray,
    q_min: np.ndarray,
    q_max: np.ndarray,
    bias: float,
    rng: np.random.Generator,
) -> np.ndarray:
    if rng.random() < bias:
        return goal.copy()
    return sample_uniform(q_min, q_max, rng)


def segment_valid(
    checker: CollisionChecker,
    a: np.ndarray,
    b: np.ndarray,
    resolution: float,
) -> bool:
    return checker.is_segment_valid(a, b, resolution)


def path_length(path: Sequence[np.ndarray]) -> float:
    if len(path) < 2:
        return 0.0
    total = 0.0
    for i in range(1, len(path)):
        total += float(np.linalg.norm(path[i] - path[i - 1]))
    return total


def within_goal(q: np.ndarray, goal: np.ndarray, tol: float) -> bool:
    return float(np.linalg.norm(q - goal)) <= tol


def reconstruct_path(nodes: list[np.ndarray], parents: list[int], end_idx: int) -> list[np.ndarray]:
    path: list[np.ndarray] = []
    i = end_idx
    while i >= 0:
        path.append(nodes[i].copy())
        i = parents[i]
    path.reverse()
    return path