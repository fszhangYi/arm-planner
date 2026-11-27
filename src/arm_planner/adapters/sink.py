"""Command sinks: push adapter command stream to mock or live controller."""

from __future__ import annotations

import threading
import time
from typing import Any, Optional, Protocol


class CommandSink(Protocol):
    def start(self, meta: dict[str, Any]) -> None: ...

    def send(self, cmd: dict[str, Any]) -> None: ...

    def stop(self, reason: str = "") -> None: ...

    def close(self) -> None: ...


class MockSink:
    """Records commands; optional artificial send delay."""

    def __init__(self, *, send_delay_s: float = 0.0) -> None:
        self.send_delay_s = max(0.0, float(send_delay_s))
        self.sent: list[dict[str, Any]] = []
        self.started = False
        self.stopped = False
        self.stop_reason = ""
        self._lock = threading.Lock()

    def start(self, meta: dict[str, Any]) -> None:
        with self._lock:
            self.started = True
            self.stopped = False
            self.stop_reason = ""
            self.sent.clear()
            self.meta = dict(meta or {})

    def send(self, cmd: dict[str, Any]) -> None:
        if self.send_delay_s > 0:
            time.sleep(self.send_delay_s)
        with self._lock:
            if self.stopped:
                return
            self.sent.append(dict(cmd))

    def stop(self, reason: str = "") -> None:
        with self._lock:
            self.stopped = True
            self.stop_reason = str(reason or "")

    def close(self) -> None:
        self.stop("close")


class LiveSinkStub:
    """Placeholder until Elite SDK / arm_cs_write is wired."""

    def __init__(self, *, message: str = "live sink not wired") -> None:
        self.message = message

    def start(self, meta: dict[str, Any]) -> None:
        raise RuntimeError(self.message)

    def send(self, cmd: dict[str, Any]) -> None:
        raise RuntimeError(self.message)

    def stop(self, reason: str = "") -> None:
        return

    def close(self) -> None:
        return
