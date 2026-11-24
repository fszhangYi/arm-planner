from __future__ import annotations

import os
from pathlib import Path


def sensors_arm_models_dir() -> Path | None:
    """Locate sensors-arm static/models (CS66 URDF + meshes)."""
    env = os.environ.get("SENSORS_ARM_MODELS", "").strip()
    candidates = []
    if env:
        candidates.append(Path(env))
    candidates.extend(
        [
            Path(r"C:\Users\user\Desktop\autodl-tmp\sensors-arm\src\sensors_arm\static\models"),
            Path(__file__).resolve().parents[3]
            / "autodl-tmp"
            / "sensors-arm"
            / "src"
            / "sensors_arm"
            / "static"
            / "models",
            Path.home() / "Desktop" / "autodl-tmp" / "sensors-arm" / "src" / "sensors_arm" / "static" / "models",
        ]
    )
    for p in candidates:
        if p and (p / "cs66" / "cs66.urdf").is_file():
            return p
    return None
