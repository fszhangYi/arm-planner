"""Builtin CS66 model discovery (fixed in-app / sensors-arm mount).

Temporary robots (e.g. client case packs) must supply absolute ``urdf_path`` /
``tool.mesh_paths`` / ``viz`` via API or YAML — no product-specific fallbacks here.
"""

from __future__ import annotations

import os
from pathlib import Path


def _candidate_models_dirs() -> list[Path]:
    env = os.environ.get("SENSORS_ARM_MODELS", "").strip()
    out: list[Path] = []
    if env:
        out.append(Path(env))
    out.extend(
        [
            Path(r"C:\Users\user\Desktop\sensors-arm\src\sensors_arm\static\models"),
            Path.home() / "Desktop" / "sensors-arm" / "src" / "sensors_arm" / "static" / "models",
            Path(r"C:\Users\user\Desktop\autodl-tmp\sensors-arm\src\sensors_arm\static\models"),
            Path(__file__).resolve().parents[3]
            / "autodl-tmp"
            / "sensors-arm"
            / "src"
            / "sensors_arm"
            / "static"
            / "models",
            Path.home()
            / "Desktop"
            / "autodl-tmp"
            / "sensors-arm"
            / "src"
            / "sensors_arm"
            / "static"
            / "models",
        ]
    )
    return out


def _score_cs66_models_dir(p: Path) -> int:
    """Score builtin CS66 completeness (URDF + EFG-C65 tool parts)."""
    score = 0
    if (p / "cs66" / "cs66.urdf").is_file():
        score += 2
    if (p / "cs66" / "meshes" / "efg_c65_base.STL").is_file():
        score += 3
    return score


def sensors_arm_models_dir() -> Path | None:
    """Locate sensors-arm static/models for **builtin CS66** URDF + meshes."""
    best: Path | None = None
    best_score = 0
    for p in _candidate_models_dirs():
        if not p or not p.is_dir():
            continue
        s = _score_cs66_models_dir(p)
        if s > best_score:
            best = p
            best_score = s
    return best if best_score > 0 else None


def resolve_cs66_tool_meshes_dir() -> Path | None:
    """Builtin CS66 EFG-C65 mesh directory."""
    for p in _candidate_models_dirs():
        d = p / "cs66" / "meshes"
        if (d / "efg_c65_base.STL").is_file():
            return d
    for p in _candidate_models_dirs():
        d = p / "cs66" / "meshes"
        if d.is_dir():
            return d
    return None


def models_public_url(abs_path: str | Path | None) -> str | None:
    """Map absolute file under builtin **CS66** subtree to ``/models/cs66/...``.

    Other product folders that happen to sit beside CS66 in sensors-arm are
    **not** exposed here — temporary models use ``/api/runtime/assets/...``.
    """
    if not abs_path:
        return None
    root = sensors_arm_models_dir()
    if root is None:
        return None
    try:
        rel = Path(abs_path).resolve().relative_to(root.resolve())
    except ValueError:
        return None
    rel_s = rel.as_posix()
    if not (rel_s == "cs66" or rel_s.startswith("cs66/")):
        return None
    return "/models/" + rel_s
