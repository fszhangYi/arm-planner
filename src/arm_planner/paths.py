from __future__ import annotations

import os
import sys
from pathlib import Path


APP_NAME = "arm-planner"


def is_frozen() -> bool:
    return bool(getattr(sys, "frozen", False) and hasattr(sys, "_MEIPASS"))


def resource_dir() -> Path:
    if is_frozen():
        return Path(sys._MEIPASS)  # type: ignore[attr-defined]
    # src/arm_planner/paths.py -> repo root
    return Path(__file__).resolve().parents[2]


def config_dir() -> Path:
    return resource_dir() / "config"


def examples_dir() -> Path:
    return config_dir() / "examples"


def user_data_dir() -> Path:
    if sys.platform.startswith("win"):
        base = os.environ.get("APPDATA") or str(Path.home() / "AppData" / "Roaming")
        return Path(base) / APP_NAME
    if sys.platform == "darwin":
        return Path.home() / "Library" / "Application Support" / APP_NAME
    return Path.home() / ".local" / "share" / APP_NAME


def local_app_dir() -> Path:
    if sys.platform.startswith("win"):
        base = os.environ.get("LOCALAPPDATA") or str(Path.home() / "AppData" / "Local")
        return Path(base) / APP_NAME
    return user_data_dir()


def ensure_user_dirs() -> dict[str, Path]:
    dirs = {
        "user": user_data_dir(),
        "local": local_app_dir(),
        "configs": user_data_dir() / "configs",
        "results": user_data_dir() / "results",
        "exports": user_data_dir() / "exports",
        "cache": local_app_dir() / "cache",
        "storage": local_app_dir() / "storage",
        "logs": local_app_dir(),
    }
    for path in dirs.values():
        path.mkdir(parents=True, exist_ok=True)
    return dirs


def active_config_pointer() -> Path:
    return user_data_dir() / "configs" / "active_config.path"


def startup_log_path() -> Path:
    ensure_user_dirs()
    return local_app_dir() / "startup.log"