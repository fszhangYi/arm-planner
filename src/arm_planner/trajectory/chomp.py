"""R9: CHOMP-lite trajectory cost-field optimization (before densify + timing).

After R5 geometric cleanup, densify the joint polyline and run covariant-style
gradient descent:

  f = w_smooth * ||accel||² + w_obs * hinge(ε − d_EE↔AABB) + w_limit * joint soft limits

Hard constraint: any colliding candidate step is rejected (line search / revert).
Endpoints are fixed. This is **not** a full voxel SDF / TrajOpt QP / external CHOMP.

See ``docs/2026-11-30 待升级内容.md`` §7.11.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any, Optional, Sequence

import numpy as np

from arm_planner.planners.common import path_length, segment_valid
from arm_planner.robot.dh import DHRobot
from arm_planner.scene.collision import CollisionChecker
from arm_planner.trajectory.path_geometry import corner_cost


def _as_pts(path: Sequence[np.ndarray]) -> list[np.ndarray]:
    return [np.asarray(p, dtype=float).reshape(-1).copy() for p in path]


def densify_joint_path(
    path: Sequence[np.ndarray], n_points: int
) -> np.ndarray:
    """Arc-length densify in joint space → (N, dof). Keeps endpoints."""
    pts = _as_pts(path)
    if len(pts) < 2:
        return np.asarray(pts, dtype=float)
    n = max(int(n_points), 2)
    if len(pts) == n:
        return np.stack(pts, axis=0)
    seg_len = [float(np.linalg.norm(pts[i + 1] - pts[i])) for i in range(len(pts) - 1)]
    total = float(sum(seg_len))
    if total < 1e-12:
        return np.stack([pts[0]] * n, axis=0)
    cum = [0.0]
    for L in seg_len:
        cum.append(cum[-1] + L)
    out = []
    for k in range(n):
        s = (k / (n - 1)) * total
        # find segment
        j = 0
        while j < len(seg_len) - 1 and cum[j + 1] < s:
            j += 1
        L = seg_len[j]
        t = 0.0 if L < 1e-12 else (s - cum[j]) / L
        t = float(np.clip(t, 0.0, 1.0))
        out.append((1.0 - t) * pts[j] + t * pts[j + 1])
    out[0] = pts[0].copy()
    out[-1] = pts[-1].copy()
    return np.stack(out, axis=0)


def _point_aabb_signed_distance(
    p: np.ndarray, center: np.ndarray, half: np.ndarray
) -> tuple[float, np.ndarray]:
    """Signed distance to AABB: >0 outside, <0 inside. Also unit outward normal approx."""
    p = np.asarray(p, dtype=float).reshape(3)
    c = np.asarray(center, dtype=float).reshape(3)
    h = np.maximum(np.asarray(half, dtype=float).reshape(3), 1e-9)
    d = np.abs(p - c) - h
    outside = np.maximum(d, 0.0)
    dist_out = float(np.linalg.norm(outside))
    if dist_out > 1e-12:
        # gradient of outside distance w.r.t. p
        g = np.zeros(3, dtype=float)
        for i in range(3):
            if d[i] > 0:
                g[i] = np.sign(p[i] - c[i]) * (outside[i] / dist_out)
        nrm = float(np.linalg.norm(g))
        if nrm > 1e-12:
            g = g / nrm
        return dist_out, g
    # inside: negative of penetration depth (max of d, which are all ≤ 0)
    # deepest axis
    i_pen = int(np.argmax(d))  # least negative / closest face
    pen = float(d[i_pen])  # ≤ 0
    g = np.zeros(3, dtype=float)
    g[i_pen] = np.sign(p[i_pen] - c[i_pen]) if abs(p[i_pen] - c[i_pen]) > 1e-12 else 1.0
    # signed distance = pen (negative); outward normal points out of box
    return pen, g


def _obstacle_primitives(scene: Any) -> list[tuple[str, np.ndarray, np.ndarray, float]]:
    """List of (kind, center, half_or_dummy, radius). kind in {aabb, sphere}."""
    out: list[tuple[str, np.ndarray, np.ndarray, float]] = []
    obstacles = getattr(scene, "obstacles", None) or []
    for obs in obstacles:
        if not getattr(obs, "enabled", True):
            continue
        pose = getattr(obs, "pose", None)
        if pose is None:
            continue
        xyz = np.asarray(pose.xyz, dtype=float).reshape(3)
        otype = str(getattr(obs, "type", "aabb") or "aabb").lower()
        if otype == "sphere":
            r = float(getattr(obs, "radius", None) or 0.05)
            out.append(("sphere", xyz, np.zeros(3), r))
        else:
            size = getattr(obs, "size", None) or [0.1, 0.1, 0.1]
            half = 0.5 * np.abs(np.asarray(size, dtype=float).reshape(3))
            out.append(("aabb", xyz, half, 0.0))
    return out


def ee_obstacle_cost_grad(
    robot: DHRobot,
    scene: Any,
    q: np.ndarray,
    *,
    epsilon: float,
    jac_step: float = 1e-4,
) -> tuple[float, np.ndarray]:
    """Hinge obstacle cost on EE position vs scene AABB/spheres + ∇_q via Jᵀ."""
    q = np.asarray(q, dtype=float).reshape(-1)
    T = robot.endeffector(q)
    p = T[:3, 3].copy()
    prims = _obstacle_primitives(scene)
    if not prims:
        return 0.0, np.zeros_like(q)

    cost = 0.0
    grad_x = np.zeros(3, dtype=float)
    eps = float(max(epsilon, 1e-4))
    for kind, center, half, radius in prims:
        if kind == "sphere":
            delta = p - center
            rn = float(np.linalg.norm(delta))
            dist = rn - float(radius)
            if rn < 1e-12:
                n = np.array([1.0, 0.0, 0.0], dtype=float)
            else:
                n = delta / rn
        else:
            dist, n = _point_aabb_signed_distance(p, center, half)
        if dist >= eps:
            continue
        gap = eps - dist
        cost += 0.5 * gap * gap
        # dc/dx = -(eps-d) * n  (n points toward increasing distance / outward)
        grad_x += -gap * n

    if cost <= 0.0 or float(np.linalg.norm(grad_x)) < 1e-16:
        return float(cost), np.zeros_like(q)

    # Numerical positional Jacobian (3×dof)
    J = np.zeros((3, q.size), dtype=float)
    step = float(jac_step)
    for i in range(q.size):
        dq = np.zeros_like(q)
        dq[i] = step
        Tp = robot.endeffector(robot.clamp(q + dq))
        J[:, i] = (Tp[:3, 3] - p) / step
    gq = J.T @ grad_x
    return float(cost), gq


def joint_limit_cost_grad(
    robot: DHRobot, q: np.ndarray, *, margin: float = 0.05
) -> tuple[float, np.ndarray]:
    """Soft hinge near q_min/q_max."""
    q = np.asarray(q, dtype=float).reshape(-1)
    qmin = np.asarray(robot.q_min, dtype=float).reshape(-1)
    qmax = np.asarray(robot.q_max, dtype=float).reshape(-1)
    m = float(max(margin, 1e-4))
    cost = 0.0
    g = np.zeros_like(q)
    for i in range(q.size):
        lo = qmin[i] + m
        hi = qmax[i] - m
        if q[i] < lo:
            gap = lo - q[i]
            cost += 0.5 * gap * gap
            g[i] -= gap
        elif q[i] > hi:
            gap = q[i] - hi
            cost += 0.5 * gap * gap
            g[i] += gap
    return float(cost), g


def smooth_accel_cost_grad(X: np.ndarray) -> tuple[float, np.ndarray]:
    """E = 0.5 Σ ||x_{i-1} − 2 x_i + x_{i+1}||² ; endpoints contribute but g[0]=g[-1]=0."""
    X = np.asarray(X, dtype=float)
    n, _dof = X.shape
    if n < 3:
        return 0.0, np.zeros_like(X)
    g = np.zeros_like(X)
    cost = 0.0
    for i in range(1, n - 1):
        d2 = X[i - 1] - 2.0 * X[i] + X[i + 1]
        cost += 0.5 * float(np.dot(d2, d2))
        # ∂/∂x_{i-1} += d2; ∂/∂x_i += -2 d2; ∂/∂x_{i+1} += d2
        g[i - 1] += d2
        g[i] += -2.0 * d2
        g[i + 1] += d2
    g[0] = 0.0
    g[-1] = 0.0
    return float(cost), g


def _path_collision_ok(
    checker: CollisionChecker, X: np.ndarray, resolution: float
) -> bool:
    for i in range(X.shape[0]):
        if not checker.is_state_valid(X[i]):
            return False
    for i in range(X.shape[0] - 1):
        if not segment_valid(checker, X[i], X[i + 1], resolution):
            return False
    return True


@dataclass
class ChompConfig:
    enabled: bool = False
    n_points: int = 48
    max_iters: int = 40
    step_size: float = 0.15
    w_smooth: float = 1.0
    w_obstacle: float = 8.0
    w_limit: float = 2.0
    obstacle_epsilon_m: float = 0.06
    limit_margin_rad: float = 0.05
    seed: int = 0

    @classmethod
    def from_extra(cls, extra: Optional[dict[str, Any]], *, seed: int = 0) -> "ChompConfig":
        e = dict(extra or {})
        raw = e.get("traj_optimize", False)
        if raw is False or raw == 0 or raw == "false" or raw is None:
            # also accept chomp: true alias
            raw2 = e.get("chomp", None)
            if raw2 is True or raw2 == 1 or raw2 == "true":
                raw = True
            elif isinstance(raw2, dict):
                raw = raw2
            else:
                return cls(enabled=False, seed=int(seed))
        if raw is True or raw == 1 or raw == "true":
            return cls(enabled=True, seed=int(e.get("traj_optimize_seed", seed)))
        cfg = cls(enabled=True, seed=int(e.get("traj_optimize_seed", seed)))
        if isinstance(raw, dict):
            if "enabled" in raw:
                cfg.enabled = bool(raw["enabled"])
            for key, attr, cast in (
                ("n_points", "n_points", int),
                ("max_iters", "max_iters", int),
                ("step_size", "step_size", float),
                ("w_smooth", "w_smooth", float),
                ("w_obstacle", "w_obstacle", float),
                ("w_limit", "w_limit", float),
                ("obstacle_epsilon_m", "obstacle_epsilon_m", float),
                ("epsilon", "obstacle_epsilon_m", float),
                ("limit_margin_rad", "limit_margin_rad", float),
            ):
                if key in raw:
                    setattr(cfg, attr, cast(raw[key]))
        return cfg


@dataclass
class ChompReport:
    ok: bool = True
    enabled: bool = False
    before_waypoints: int = 0
    after_waypoints: int = 0
    before_length: float = 0.0
    after_length: float = 0.0
    before_corner: float = 0.0
    after_corner: float = 0.0
    before_smooth_cost: float = 0.0
    after_smooth_cost: float = 0.0
    before_obs_cost: float = 0.0
    after_obs_cost: float = 0.0
    iters_ran: int = 0
    accepted_steps: int = 0
    message: str = ""

    def to_dict(self) -> dict[str, Any]:
        return {
            "ok": self.ok,
            "enabled": self.enabled,
            "before_waypoints": self.before_waypoints,
            "after_waypoints": self.after_waypoints,
            "before_length": self.before_length,
            "after_length": self.after_length,
            "length_delta": self.after_length - self.before_length,
            "before_corner": self.before_corner,
            "after_corner": self.after_corner,
            "before_smooth_cost": self.before_smooth_cost,
            "after_smooth_cost": self.after_smooth_cost,
            "smooth_delta": self.after_smooth_cost - self.before_smooth_cost,
            "before_obs_cost": self.before_obs_cost,
            "after_obs_cost": self.after_obs_cost,
            "obs_delta": self.after_obs_cost - self.before_obs_cost,
            "iters_ran": self.iters_ran,
            "accepted_steps": self.accepted_steps,
            "message": self.message,
        }


def _total_obs_limit(
    robot: DHRobot, scene: Any, X: np.ndarray, cfg: ChompConfig
) -> tuple[float, float]:
    obs = 0.0
    lim = 0.0
    for i in range(X.shape[0]):
        c_o, _ = ee_obstacle_cost_grad(
            robot, scene, X[i], epsilon=cfg.obstacle_epsilon_m
        )
        c_l, _ = joint_limit_cost_grad(robot, X[i], margin=cfg.limit_margin_rad)
        obs += c_o
        lim += c_l
    return obs, lim


def optimize_trajectory_chomp(
    robot: DHRobot,
    checker: CollisionChecker,
    path: Sequence[np.ndarray],
    resolution: float,
    config: Optional[ChompConfig] = None,
    *,
    scene: Any = None,
) -> tuple[list[np.ndarray], ChompReport]:
    """Run CHOMP-lite. Returns collision-checked polyline or original on failure/disable."""
    cfg = config or ChompConfig()
    pts0 = _as_pts(path)
    report = ChompReport(
        enabled=bool(cfg.enabled),
        before_waypoints=len(pts0),
        before_length=path_length(pts0),
        before_corner=corner_cost(pts0),
    )
    if not cfg.enabled or len(pts0) < 2:
        report.after_waypoints = len(pts0)
        report.after_length = report.before_length
        report.after_corner = report.before_corner
        report.message = "skipped"
        return pts0, report

    scene = scene if scene is not None else getattr(checker, "scene", None)
    X = densify_joint_path(pts0, int(cfg.n_points))
    res = float(resolution)
    if not _path_collision_ok(checker, X, res):
        # Densify landed on collision (rare) — try with input as-is padded
        report.ok = False
        report.message = "reject: densified seed path collides"
        report.after_waypoints = len(pts0)
        report.after_length = report.before_length
        report.after_corner = report.before_corner
        return pts0, report

    def _weighted_costs(Xm: np.ndarray) -> tuple[float, float, float, float]:
        sm_c, _ = smooth_accel_cost_grad(Xm)
        ob_c, lim_c = _total_obs_limit(robot, scene, Xm, cfg)
        total = (
            float(cfg.w_smooth) * sm_c
            + float(cfg.w_obstacle) * ob_c
            + float(cfg.w_limit) * lim_c
        )
        return total, sm_c, ob_c, lim_c

    total0, sm0, ob0, lim0 = _weighted_costs(X)
    report.before_smooth_cost = sm0
    report.before_obs_cost = ob0 + lim0

    eta0 = float(cfg.step_size)
    accepted = 0
    iters = 0
    cur_total = total0
    for it in range(int(cfg.max_iters)):
        iters = it + 1
        _sm_c, sm_g = smooth_accel_cost_grad(X)
        g = float(cfg.w_smooth) * sm_g
        for i in range(1, X.shape[0] - 1):
            _c_o, g_o = ee_obstacle_cost_grad(
                robot, scene, X[i], epsilon=cfg.obstacle_epsilon_m
            )
            _c_l, g_l = joint_limit_cost_grad(robot, X[i], margin=cfg.limit_margin_rad)
            g[i] += float(cfg.w_obstacle) * g_o + float(cfg.w_limit) * g_l
        g[0] = 0.0
        g[-1] = 0.0
        gn = float(np.linalg.norm(g))
        if gn < 1e-9:
            break

        # Backtracking: require collision-free AND non-increasing total cost.
        step_ok = False
        eta = eta0
        for _ls in range(10):
            X_cand = X.copy()
            X_cand[1:-1] = X[1:-1] - eta * g[1:-1]
            for i in range(1, X_cand.shape[0] - 1):
                X_cand[i] = robot.clamp(X_cand[i])
            X_cand[0] = X[0]
            X_cand[-1] = X[-1]
            if not _path_collision_ok(checker, X_cand, res):
                eta *= 0.5
                continue
            tot_c, _, _, _ = _weighted_costs(X_cand)
            if tot_c <= cur_total + 1e-12:
                X = X_cand
                cur_total = tot_c
                accepted += 1
                step_ok = True
                break
            eta *= 0.5
        if not step_ok:
            break

    _tot1, sm1, ob1, lim1 = _weighted_costs(X)
    report.after_smooth_cost = sm1
    report.after_obs_cost = ob1 + lim1
    report.iters_ran = iters
    report.accepted_steps = accepted

    # Final safety
    if not _path_collision_ok(checker, X, res):
        report.ok = False
        report.message = "reject: path invalid after CHOMP"
        report.after_waypoints = len(pts0)
        report.after_length = report.before_length
        report.after_corner = report.before_corner
        return pts0, report

    out = [X[i].copy() for i in range(X.shape[0])]
    report.after_waypoints = len(out)
    report.after_length = path_length(out)
    report.after_corner = corner_cost(out)
    report.message = (
        f"R9 CHOMP-lite: wp {report.before_waypoints}→{report.after_waypoints}, "
        f"smooth {report.before_smooth_cost:.4f}→{report.after_smooth_cost:.4f}, "
        f"obs {report.before_obs_cost:.4f}→{report.after_obs_cost:.4f}, "
        f"iters {iters}/{accepted} ok"
    )
    return out, report
