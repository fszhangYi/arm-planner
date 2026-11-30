"""Builtin model discovery and ``/models`` mount root (CS66 + EC616).

Both **CS66** and **EC616** ship under ``config/models/`` in this repo.
Optional override: ``SENSORS_ARM_MODELS`` or a local sensors-arm checkout
(used only as fallback when a packaged tree is incomplete).
"""

from __future__ import annotations

import os
import shutil
from pathlib import Path


def packaged_models_dir() -> Path:
    """Repo-packaged models (``config/models``): ``cs66/`` + ``ec616/``."""
    from arm_planner.paths import config_dir

    return config_dir() / "models"


def _candidate_external_models_dirs() -> list[Path]:
    """Optional external overlays (legacy sensors-arm); never required."""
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
    """Legacy external models root (sensors-arm); prefer packaged when complete."""
    best: Path | None = None
    best_score = 0
    for p in _candidate_external_models_dirs():
        if not p or not p.is_dir():
            continue
        s = _score_cs66_models_dir(p)
        if s > best_score:
            best = p
            best_score = s
    return best if best_score > 0 else None


def resolve_cs66_models_dir() -> Path | None:
    """Packaged CS66 models directory (``config/models/cs66``), else external."""
    d = packaged_models_dir() / "cs66"
    if (d / "cs66.urdf").is_file():
        return d
    sensors = sensors_arm_models_dir()
    if sensors is not None:
        d2 = sensors / "cs66"
        if (d2 / "cs66.urdf").is_file():
            return d2
    return None


def resolve_cs66_tool_meshes_dir() -> Path | None:
    """Builtin CS66 EFG-C65 mesh directory."""
    d = resolve_cs66_models_dir()
    if d is not None:
        meshes = d / "meshes"
        if (meshes / "efg_c65_base.STL").is_file() or meshes.is_dir():
            return meshes
    for p in _candidate_external_models_dirs():
        meshes = p / "cs66" / "meshes"
        if (meshes / "efg_c65_base.STL").is_file():
            return meshes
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
    """Directory mounted at ``/models`` containing ``cs66/`` and/or ``ec616/``.

    Prefers packaged ``config/models`` when both builtins are present so a fresh
    clone works without sensors-arm.
    """
    from arm_planner.paths import local_app_dir

    packaged = packaged_models_dir()
    has_ec = (packaged / "ec616" / "ec616.urdf").is_file()
    has_cs = (packaged / "cs66" / "cs66.urdf").is_file()

    if has_ec and has_cs:
        return packaged

    sensors = sensors_arm_models_dir()
    if not has_cs and sensors is not None and (sensors / "cs66" / "cs66.urdf").is_file():
        # Fill missing CS66 from external; keep EC616 from package when present.
        overlay = local_app_dir() / "models_mount"
        overlay.mkdir(parents=True, exist_ok=True)
        _link_or_copy_tree(sensors / "cs66", overlay / "cs66")
        if has_ec:
            _link_or_copy_tree(packaged / "ec616", overlay / "ec616")
        if any(overlay.iterdir()):
            return overlay

    if has_ec or has_cs:
        return packaged

    # Last resort: pure external root that already has both.
    if sensors is not None and (sensors / "cs66" / "cs66.urdf").is_file():
        return sensors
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
        candidates = [packaged_models_dir(), sensors_arm_models_dir()]
        cs66 = resolve_cs66_models_dir()
        if cs66 is not None:
            candidates.append(cs66.parent)
        for candidate in candidates:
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
