"""Runtime hook: fix DLL search path before importing PyQt (win-win package)."""

from __future__ import annotations

import os
import sys


def _bootstrap() -> None:
    if not getattr(sys, "frozen", False):
        return
    base = getattr(sys, "_MEIPASS", None)
    if not base:
        return
    try:
        os.add_dll_directory(base)
    except Exception:
        pass
    os.environ["PATH"] = base + os.pathsep + os.environ.get("PATH", "")
    for key in (
        "QT_PLUGIN_PATH",
        "QT_QPA_PLATFORM_PLUGIN_PATH",
        "PYTHONPATH",
    ):
        os.environ.pop(key, None)
    for key in list(os.environ):
        if key.startswith("CONDA_"):
            os.environ.pop(key, None)


_bootstrap()