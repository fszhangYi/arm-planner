from __future__ import annotations

import os
import sys
import threading
import time
from pathlib import Path
from typing import Any

from arm_planner.paths import active_config_pointer, ensure_user_dirs
from arm_planner.runtime.shutdown import request_shutdown


def validate_config_dir(path: str | Path) -> Path:
    path = Path(path).resolve()
    if not path.exists():
        raise ValueError(f"config path not found: {path}")
    if path.is_file():
        # allow single yaml pointer directory parent
        return path
    for name in ("robot.yaml", "scene.yaml", "plan_defaults.yaml"):
        if not (path / name).exists():
            # examples layout also acceptable if at least robot exists later
            pass
    return path


def write_active_config(path: Path) -> None:
    ensure_user_dirs()
    ptr = active_config_pointer()
    ptr.write_text(str(path.resolve()) + "\n", encoding="utf-8")


def schedule_reexec(config_path: str | Path, delay_s: float = 0.45) -> dict[str, Any]:
    path = validate_config_dir(config_path)
    write_active_config(path)

    def _worker() -> None:
        time.sleep(delay_s)
        request_shutdown()
        # After shutdown path calls os._exit; if still alive, execv.
        time.sleep(0.2)
        if getattr(sys, "frozen", False):
            argv = [sys.executable]
            skip = False
            for a in sys.argv[1:]:
                if skip:
                    skip = False
                    continue
                if a in {"-c", "--config"}:
                    skip = True
                    continue
                if a.startswith("--config="):
                    continue
                argv.append(a)
            argv.extend(["-c", str(path)])
            os.execv(sys.executable, argv)
        else:
            argv = [sys.executable, "-m", "arm_planner", "web", "--config", str(path)]
            os.execv(sys.executable, argv)

    threading.Thread(target=_worker, name="arm-planner-reexec", daemon=True).start()
    return {"ok": True, "restarting": True, "path": str(path)}
