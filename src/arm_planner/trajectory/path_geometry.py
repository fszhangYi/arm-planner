"""R5: path geometry optimization (before densify + timing).

Operates on a joint-space polyline. Collision is a hard constraint:
any candidate that fails ``is_state_valid`` / ``is_segment_valid`` is rejected.

Stages (all optional via flags):
  1. Enhanced geometric shortcut (reuse planners.common.shortcut_path)
  2. Collision-constrained Laplacian smooth (cut corners without leaving free space)
  3. Simple clearance nudge (maximize free radius probes — no full SDF)

This is **not** time parameterization and not CHOMP/TrajOpt (R9).
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any, Optional, Sequence

import numpy as np

from arm_planner.planners.common import path_length, segment_valid, shortcut_path
from arm_planner.scene.collision import CollisionChecker


def _as_pts(path: Sequence[np.ndarray]) -> list[np.ndarray]:
    return [np.asarray(p, dtype=float).reshape(-1).copy() for p in path]


def corner_cost(path: Sequence[np.ndarray]) -> float:
    """Sum of turning angles (rad) at interior waypoints; 0 if < 3 points."""
    pts = _as_pts(path)
    if len(pts) < 3:
        return 0.0
    total = 0.0
    for i in range(1, len(pts) - 1):
        a = pts[i] - pts[i - 1]
        b = pts[i + 1] - pts[i]
        na = float(np.linalg.norm(a))
        nb = float(np.linalg.norm(b))
        if na < 1e-12 or nb < 1e-12:
            continue
        c = float(np.clip(np.dot(a, b) / (na * nb), -1.0, 1.0))
        total += float(np.arccos(c))
    return total


def _state_and_segments_ok(
    checker: CollisionChecker,
    prev: np.ndarray,
    q: np.ndarray,
    nxt: np.ndarray,
    resolution: float,
) -> bool:
    if not checker.is_state_valid(q):
        return False
    if not segment_valid(checker, prev, q, resolution):
        return False
    if not segment_valid(checker, q, nxt, resolution):
        return False
    return True


def smooth_path(
    checker: CollisionChecker,
    path: Sequence[np.ndarray],
    resolution: float,
    *,
    passes: int = 4,
    alpha: float = 0.4,
) -> list[np.ndarray]:
    """Laplacian smooth: pull interior points toward neighbor midpoints if collision-free."""
    pts = _as_pts(path)
    if len(pts) <= 2 or passes <= 0:
        return pts
    a = float(np.clip(alpha, 0.05, 0.9))
    for _ in range(int(passes)):
        changed = False
        nxt = [pts[0].copy()]
        for i in range(1, len(pts) - 1):
            mid = 0.5 * (pts[i - 1] + pts[i + 1])
            cand = (1.0 - a) * pts[i] + a * mid
            if _state_and_segments_ok(checker, pts[i - 1], cand, pts[i + 1], resolution):
                nxt.append(cand)
                if float(np.linalg.norm(cand - pts[i])) > 1e-9:
                    changed = True
            else:
                # Shrink step once toward mid.
                cand2 = (1.0 - 0.5 * a) * pts[i] + (0.5 * a) * mid
                if _state_and_segments_ok(
                    checker, pts[i - 1], cand2, pts[i + 1], resolution
                ):
                    nxt.append(cand2)
                    if float(np.linalg.norm(cand2 - pts[i])) > 1e-9:
                        changed = True
                else:
                    nxt.append(pts[i].copy())
        nxt.append(pts[-1].copy())
        pts = nxt
        if not changed:
            break
    return pts


def _free_radius(
    checker: CollisionChecker,
    q: np.ndarray,
    direction: np.ndarray,
    resolution: float,
    *,
    max_r: float,
    prev: Optional[np.ndarray] = None,
    nxt: Optional[np.ndarray] = None,
) -> float:
    """Largest t in [0, max_r] along unit direction that stays free (and segments if given)."""
    d = np.asarray(direction, dtype=float).reshape(-1)
    n = float(np.linalg.norm(d))
    if n < 1e-12 or max_r <= 0:
        return 0.0
    d = d / n
    lo, hi = 0.0, float(max_r)
    best = 0.0
    for _ in range(10):
        mid = 0.5 * (lo + hi)
        cand = q + mid * d
        ok = checker.is_state_valid(cand)
        if ok and prev is not None:
            ok = segment_valid(checker, prev, cand, resolution)
        if ok and nxt is not None:
            ok = segment_valid(checker, cand, nxt, resolution)
        if ok:
            best = mid
            lo = mid
        else:
            hi = mid
        if hi - lo < 1e-4:
            break
    return best


def clearance_nudge(
    checker: CollisionChecker,
    path: Sequence[np.ndarray],
    resolution: float,
    *,
    passes: int = 2,
    step: float = 0.05,
    probes: int = 8,
    rng: Optional[np.random.Generator] = None,
) -> list[np.ndarray]:
    """Push interior waypoints along the probe with the largest free radius (simple 'potential')."""
    pts = _as_pts(path)
    if len(pts) <= 2 or passes <= 0 or step <= 0:
        return pts
    rng = rng or np.random.default_rng(0)
    dof = int(pts[0].size)
    n_probe = max(4, int(probes))
    for _ in range(int(passes)):
        for i in range(1, len(pts) - 1):
            q = pts[i]
            prev, nxt = pts[i - 1], pts[i + 1]
            # Chord-normal bias: away from the segment mid (opens clearance if pinched).
            mid = 0.5 * (prev + nxt)
            bias = q - mid
            dirs: list[np.ndarray] = []
            if float(np.linalg.norm(bias)) > 1e-9:
                dirs.append(bias)
            for _k in range(n_probe):
                dirs.append(rng.normal(size=dof))
            best_dir = None
            best_r = 0.0
            for d in dirs:
                r = _free_radius(
                    checker,
                    q,
                    d,
                    resolution,
                    max_r=float(step) * 3.0,
                    prev=prev,
                    nxt=nxt,
                )
                if r > best_r:
                    best_r = r
                    best_dir = d
            if best_dir is None or best_r < 1e-6:
                continue
            move = min(float(step), 0.6 * best_r)
            d = np.asarray(best_dir, dtype=float).reshape(-1)
            d = d / (float(np.linalg.norm(d)) + 1e-12)
            cand = q + move * d
            if _state_and_segments_ok(checker, prev, cand, nxt, resolution):
                pts[i] = cand
    return pts


@dataclass
class PathOptimizeConfig:
    """Tunables; usually filled from PlanParams.extra."""

    enabled: bool = True
    shortcut_rounds: int = 64
    smooth_passes: int = 4
    smooth_alpha: float = 0.4
    clearance_passes: int = 2
    clearance_step: float = 0.05
    clearance_probes: int = 8
    enable_shortcut: bool = True
    enable_smooth: bool = True
    enable_clearance: bool = True
    seed: int = 0

    @classmethod
    def from_extra(cls, extra: Optional[dict[str, Any]], *, seed: int = 0) -> "PathOptimizeConfig":
        e = dict(extra or {})
        # path_optimize: bool | dict | missing
        raw = e.get("path_optimize", True)
        if raw is False or raw == 0 or raw == "false":
            return cls(enabled=False, seed=int(seed))
        cfg = cls(seed=int(e.get("path_optimize_seed", seed)))
        if isinstance(raw, dict):
            if "enabled" in raw:
                cfg.enabled = bool(raw["enabled"])
            if "shortcut_rounds" in raw:
                cfg.shortcut_rounds = int(raw["shortcut_rounds"])
            if "smooth_passes" in raw:
                cfg.smooth_passes = int(raw["smooth_passes"])
            if "smooth_alpha" in raw:
                cfg.smooth_alpha = float(raw["smooth_alpha"])
            if "clearance_passes" in raw:
                cfg.clearance_passes = int(raw["clearance_passes"])
            if "clearance_step" in raw:
                cfg.clearance_step = float(raw["clearance_step"])
            if "clearance_probes" in raw:
                cfg.clearance_probes = int(raw["clearance_probes"])
            for key, attr in (
                ("shortcut", "enable_shortcut"),
                ("smooth", "enable_smooth"),
                ("clearance", "enable_clearance"),
            ):
                if key in raw:
                    setattr(cfg, attr, bool(raw[key]))
        # Flat overrides (also honor legacy shortcut_rounds)
        if "shortcut_rounds" in e and not isinstance(raw, dict):
            cfg.shortcut_rounds = int(e["shortcut_rounds"])
        if "path_optimize_smooth_passes" in e:
            cfg.smooth_passes = int(e["path_optimize_smooth_passes"])
        if "path_optimize_clearance_passes" in e:
            cfg.clearance_passes = int(e["path_optimize_clearance_passes"])
        return cfg


@dataclass
class PathOptimizeReport:
    ok: bool = True
    enabled: bool = True
    before_waypoints: int = 0
    after_waypoints: int = 0
    before_length: float = 0.0
    after_length: float = 0.0
    before_corner: float = 0.0
    after_corner: float = 0.0
    stages: list[str] = field(default_factory=list)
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
            "corner_delta": self.after_corner - self.before_corner,
            "stages": list(self.stages),
            "message": self.message,
        }


def optimize_path_geometry(
    checker: CollisionChecker,
    path: Sequence[np.ndarray],
    resolution: float,
    config: Optional[PathOptimizeConfig] = None,
) -> tuple[list[np.ndarray], PathOptimizeReport]:
    """Run R5 stages. Always returns a collision-checked polyline (or original on disable)."""
    cfg = config or PathOptimizeConfig()
    pts0 = _as_pts(path)
    report = PathOptimizeReport(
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

    pts = pts0
    rng = np.random.default_rng(int(cfg.seed))
    res = float(resolution)

    if cfg.enable_shortcut and len(pts) > 2:
        pts = shortcut_path(
            checker, pts, res, rng=rng, rounds=int(cfg.shortcut_rounds)
        )
        report.stages.append(f"shortcut→{len(pts)}")

    if cfg.enable_smooth and len(pts) > 2:
        pts = smooth_path(
            checker,
            pts,
            res,
            passes=int(cfg.smooth_passes),
            alpha=float(cfg.smooth_alpha),
        )
        report.stages.append(f"smooth×{int(cfg.smooth_passes)}")

    if cfg.enable_clearance and len(pts) > 2:
        pts = clearance_nudge(
            checker,
            pts,
            res,
            passes=int(cfg.clearance_passes),
            step=float(cfg.clearance_step),
            probes=int(cfg.clearance_probes),
            rng=rng,
        )
        report.stages.append(f"clearance×{int(cfg.clearance_passes)}")

    # Final light prune after smooth/clearance may re-enable shortcuts.
    if cfg.enable_shortcut and len(pts) > 2:
        pruned = shortcut_path(
            checker, pts, res, rng=rng, rounds=max(8, int(cfg.shortcut_rounds) // 4)
        )
        if len(pruned) <= len(pts):
            pts = pruned
            report.stages.append(f"re-shortcut→{len(pts)}")

    # Safety: never return a colliding polyline; fall back to input.
    for i in range(len(pts)):
        if not checker.is_state_valid(pts[i]):
            report.ok = False
            report.message = f"reject: waypoint {i} invalid after optimize"
            report.after_waypoints = len(pts0)
            report.after_length = report.before_length
            report.after_corner = report.before_corner
            return pts0, report
    for i in range(len(pts) - 1):
        if not segment_valid(checker, pts[i], pts[i + 1], res):
            report.ok = False
            report.message = f"reject: segment {i}-{i+1} invalid after optimize"
            report.after_waypoints = len(pts0)
            report.after_length = report.before_length
            report.after_corner = report.before_corner
            return pts0, report

    report.after_waypoints = len(pts)
    report.after_length = path_length(pts)
    report.after_corner = corner_cost(pts)
    report.message = (
        f"R5 path geometry: wp {report.before_waypoints}→{report.after_waypoints}, "
        f"len {report.before_length:.4f}→{report.after_length:.4f}, "
        f"corner {report.before_corner:.3f}→{report.after_corner:.3f}"
    )
    return pts, report
