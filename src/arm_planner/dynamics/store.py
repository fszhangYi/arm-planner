"""Persist identified dynamics under profile config dir."""

from __future__ import annotations

from pathlib import Path
from typing import Any, Optional

import yaml

from arm_planner.paths import profile_config_dir

DYNAMICS_FILENAME = "dynamics.yaml"


def profile_dynamics_path(profile_id: Optional[str] = None) -> Path:
    pid = str(profile_id or "_default")
    return profile_config_dir(pid) / DYNAMICS_FILENAME


def load_dynamics(path: Path) -> Optional[dict[str, Any]]:
    if not path.exists():
        return None
    try:
        with path.open("r", encoding="utf-8") as f:
            data = yaml.safe_load(f) or {}
    except OSError:
        return None
    return data if isinstance(data, dict) else None


def save_dynamics(path: Path, payload: dict[str, Any]) -> str:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8") as f:
        yaml.safe_dump(payload, f, allow_unicode=True, sort_keys=False)
    return str(path)