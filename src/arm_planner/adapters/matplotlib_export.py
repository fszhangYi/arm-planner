from __future__ import annotations

from pathlib import Path
from typing import Iterable

import numpy as np

from arm_planner.paths import ensure_user_dirs
from arm_planner.types import PlanResult


def export_plan_pngs(
    result: PlanResult,
    views: Iterable[str] | None = None,
    out_dir: Path | None = None,
) -> dict[str, str]:
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    views = list(views or ["workspace", "joints", "tree"])
    ensure_user_dirs()
    out_dir = Path(out_dir or (ensure_user_dirs()["exports"] / result.job_id))
    out_dir.mkdir(parents=True, exist_ok=True)
    paths: dict[str, str] = {}

    qs = np.array([p.q for p in result.path], dtype=float) if result.path else np.zeros((0, 1))

    if "joints" in views:
        fig, ax = plt.subplots(figsize=(7, 4))
        if qs.size:
            for j in range(qs.shape[1]):
                ax.plot(qs[:, j], label=f"q{j+1}")
            ax.legend(loc="best", fontsize=8)
        ax.set_title(f"Joints — {result.algorithm}")
        ax.set_xlabel("waypoint")
        ax.grid(True, alpha=0.3)
        fp = out_dir / "joints.png"
        fig.tight_layout()
        fig.savefig(fp, dpi=120)
        plt.close(fig)
        paths["joints"] = str(fp)

    if "workspace" in views:
        fig, ax = plt.subplots(figsize=(5, 5))
        if qs.size and qs.shape[1] >= 2:
            ax.plot(qs[:, 0], qs[:, 1], "-o", markersize=3, color="#3dd6c6")
            ax.scatter([qs[0, 0]], [qs[0, 1]], c="#4ade80", s=40, zorder=3)
            ax.scatter([qs[-1, 0]], [qs[-1, 1]], c="#f0b429", s=40, zorder=3)
        ax.set_title("Joint projection q0-q1")
        ax.set_xlabel("q0")
        ax.set_ylabel("q1")
        ax.grid(True, alpha=0.3)
        ax.set_aspect("equal", adjustable="datalim")
        fp = out_dir / "workspace.png"
        fig.tight_layout()
        fig.savefig(fp, dpi=120)
        plt.close(fig)
        paths["workspace"] = str(fp)

    if "tree" in views:
        fig, ax = plt.subplots(figsize=(5, 5))
        tree = result.tree
        if tree and tree.nodes:
            by_id = {n.id: n for n in tree.nodes}
            for n in tree.nodes:
                if n.parent is None or n.parent not in by_id:
                    continue
                p = by_id[n.parent]
                if len(n.q) >= 2 and len(p.q) >= 2:
                    ax.plot([p.q[0], n.q[0]], [p.q[1], n.q[1]], color="#3a4d66", lw=0.6)
        if qs.size and qs.shape[1] >= 2:
            ax.plot(qs[:, 0], qs[:, 1], color="#3dd6c6", lw=2)
        ax.set_title("Tree / path sketch")
        ax.grid(True, alpha=0.3)
        fp = out_dir / "tree.png"
        fig.tight_layout()
        fig.savefig(fp, dpi=120)
        plt.close(fig)
        paths["tree"] = str(fp)

    return paths