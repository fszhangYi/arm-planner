from __future__ import annotations

import heapq
import time
from typing import Callable

import numpy as np

from arm_planner.planners import common as C
from arm_planner.planners._result import make_result
from arm_planner.scene.collision import CollisionChecker
from arm_planner.types import PlanParams, PlanResult


class PRMPlanner:
    name = "prm"

    def plan(
        self,
        start: np.ndarray,
        goal: np.ndarray,
        robot: object,
        checker: CollisionChecker,
        params: PlanParams,
        cancel: Callable[[], bool],
    ) -> PlanResult:
        t0 = time.perf_counter()
        seed = int(params.seed if params.seed is not None else 0)
        rng = np.random.default_rng(seed)
        start = np.asarray(start, dtype=float).reshape(-1)
        goal = np.asarray(goal, dtype=float).reshape(-1)
        q_min = np.asarray(robot.q_min, dtype=float)  # type: ignore[attr-defined]
        q_max = np.asarray(robot.q_max, dtype=float)  # type: ignore[attr-defined]
        n_samples = min(int(params.extra.get("n_samples", 400)), 5000)
        k = int(params.extra.get("k_neighbors", 10))

        if not checker.is_state_valid(start) or not checker.is_state_valid(goal):
            return make_result(
                algorithm=self.name, params=params, robot=robot, start=start, goal=goal,
                seed=seed, t0=t0, success=False, message="start/goal invalid",
                path=[], n_nodes=0, n_iterations=0,
            )

        nodes = [start.copy(), goal.copy()]
        for i in range(n_samples):
            if cancel():
                return make_result(
                    algorithm=self.name, params=params, robot=robot, start=start, goal=goal,
                    seed=seed, t0=t0, success=False, message="cancelled",
                    path=[], n_nodes=len(nodes), n_iterations=i,
                )
            q = C.sample_uniform(q_min, q_max, rng)
            if checker.is_state_valid(q):
                nodes.append(q)

        graph: list[list[tuple[int, float]]] = [[] for _ in nodes]
        for i, qi in enumerate(nodes):
            if cancel():
                break
            dists = [(float(np.linalg.norm(qi - qj)), j) for j, qj in enumerate(nodes) if j != i]
            dists.sort()
            for _, j in dists[:k]:
                if C.segment_valid(checker, nodes[i], nodes[j], float(params.collision_resolution)):
                    d = float(np.linalg.norm(nodes[i] - nodes[j]))
                    graph[i].append((j, d))
                    graph[j].append((i, d))

        # Dijkstra from 0 to 1
        dist = {0: 0.0}
        prev: dict[int, int | None] = {0: None}
        heap = [(0.0, 0)]
        visited = set()
        while heap:
            if cancel():
                return make_result(
                    algorithm=self.name, params=params, robot=robot, start=start, goal=goal,
                    seed=seed, t0=t0, success=False, message="cancelled",
                    path=[], n_nodes=len(nodes), n_iterations=n_samples,
                )
            d,u = heapq.heappop(heap)
            if u in visited:
                continue
            visited.add(u)
            if u == 1:
                break
            for v, w in graph[u]:
                nd = d + w
                if nd < dist.get(v, float("inf")):
                    dist[v] = nd
                    prev[v] = u
                    heapq.heappush(heap, (nd, v))

        if 1 not in prev and 1 not in dist:
            return make_result(
                algorithm=self.name, params=params, robot=robot, start=start, goal=goal,
                seed=seed, t0=t0, success=False, message="roadmap path not found",
                path=[], n_nodes=len(nodes), n_iterations=n_samples,
            )
        path_idx = []
        cur: int | None = 1
        while cur is not None:
            path_idx.append(cur)
            cur = prev.get(cur)
        path_idx.reverse()
        path = [nodes[i] for i in path_idx]
        return make_result(
            algorithm=self.name, params=params, robot=robot, start=start, goal=goal,
            seed=seed, t0=t0, success=True, message="ok",
            path=path, n_nodes=len(nodes), n_iterations=n_samples,
        )