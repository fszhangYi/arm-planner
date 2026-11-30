"""Builtin model discovery and ``/models`` mount root (CS66 + EC616).

- **CS66**: still discovered from sensors-arm (or ``SENSORS_ARM_MODELS``).
- **EC616**: packaged under ``config/models/ec616`` in this repo.

Temporary robots outside these builtins must supply absolute ``urdf_path`` /
``tool.mesh_paths`` / ``viz`` via API or YAML (session assets).
"""

from __future__ import annotations

import os
import shutil
from pathlib import Path


def packaged_models_dir() -> Path:
    """Repo-packaged models (``config/models``), e.g. builtin EC616."""
    from arm_planner.paths import config_dir

    return config_dir() / "models"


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


def resolve_ec616_models_dir() -> Path | None:
    """Packaged Elite EC616 models directory."""
    d = packaged_models_dir() / "ec616"
    if (d / "ec616.urdf").is_file():
        return d
    return None


def resolve_ec616_tool_meshes_dir() -> Path | None:
    d = resolve_ec616_models_dir()
    if d is None:
        return None
    meshes = d / "meshes"
    return meshes if meshes.is_dir() else None


def _link_or_copy_tree(src: Path, dst: Path) -> None:
    if dst.exists():
        return
    dst.parent.mkdir(parents=True, exist_ok=True)
    try:
        os.symlink(str(src.resolve()), str(dst), target_is_directory=True)
        return
    except OSError:
        pass
    shutil.copytree(src, dst)


def models_mount_dir() -> Path | None:
    """Directory mounted at ``/models`` containing ``cs66/`` and/or ``ec616/``."""
    from arm_planner.paths import local_app_dir

    packaged = packaged_models_dir()
    sensors = sensors_arm_models_dir()
    has_ec = (packaged / "ec616" / "ec616.urdf").is_file()
    has_cs = sensors is not None and (sensors / "cs66" / "cs66.urdf").is_file()
    if not has_ec and not has_cs:
        return None

    # Fast path: sensors root already has both (unlikely for ec616)
    if has_cs and has_ec and sensors is not None:
        if (sensors / "ec616" / "ec616.urdf").is_file():
            return sensors

    overlay = local_app_dir() / "models_mount"
    overlay.mkdir(parents=True, exist_ok=True)
    if has_cs and sensors is not None:
        _link_or_copy_tree(sensors / "cs66", overlay / "cs66")
    if has_ec:
        _link_or_copy_tree(packaged / "ec616", overlay / "ec616")
    if any(overlay.iterdir()):
        return overlay
    return None


def models_public_url(abs_path: str | Path | None) -> str | None:
    """Map absolute file under the ``/models`` mount to a public URL.

    Allows ``cs66/...`` and ``ec616/...`` only.
    """
    if not abs_path:
        return None
    root = models_mount_dir()
    if root is None:
        return None
    try:
        rel = Path(abs_path).resolve().relative_to(root.resolve())
    except ValueError:
        # Also accept packaged / sensors absolute paths before overlay copy
        for candidate in (packaged_models_dir(), sensors_arm_models_dir()):
            if candidate is None or not candidate.is_dir():
                continue
            try:
                rel = Path(abs_path).resolve().relative_to(candidate.resolve())
                break
            except ValueError:
                continue
        else:
            return None
    rel_s = rel.as_posix()
    if not (
        rel_s == "cs66"
        or rel_s.startswith("cs66/")
        or rel_s == "ec616"
        or rel_s.startswith("ec616/")
    ):
        return None
    return "/models/" + rel_s
