from __future__ import annotations

import os
import signal
import threading
import time
from typing import Any, Callable, Optional

_lock = threading.Lock()
_requested = False
_server: Any = None
_on_stop: Optional[Callable[[], None]] = None


def bind(server: Any = None, on_stop: Optional[Callable[[], None]] = None) -> None:
    global _server, _on_stop
    _server = server
    _on_stop = on_stop


def request_shutdown() -> dict[str, Any]:
    global _requested
    with _lock:
        if _requested:
            return {"ok": True, "message": "shutdown already requested"}
        _requested = True

    try:
        from arm_planner.web.deps import get_service

        get_service().request_cancel()
    except Exception:
        pass

    if _server is not None:
        try:
            _server.should_exit = True
        except Exception:
            pass

    def _shutdown_worker() -> None:
        try:
            if _on_stop:
                _on_stop()
        finally:
            time.sleep(0.05)
            os._exit(0)

    def _force_exit() -> None:
        time.sleep(1.0)
        os._exit(0)

    threading.Thread(target=_shutdown_worker, name="arm-planner-shutdown", daemon=True).start()
    threading.Thread(target=_force_exit, name="arm-planner-force-exit", daemon=True).start()
    return {"ok": True, "message": "shutdown requested"}


def install_signal_handlers() -> None:
    def _handler(signum, frame) -> None:  # noqa: ANN001
        request_shutdown()

    try:
        signal.signal(signal.SIGINT, _handler)
        signal.signal(signal.SIGTERM, _handler)
    except Exception:
        pass