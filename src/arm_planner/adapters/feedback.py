"""Feedback sources: measured joints / robot status (mock or RTSI)."""

from __future__ import annotations

import math
import threading
import time
from typing import Any, Optional, Protocol, Sequence


class FeedbackSource(Protocol):
    def start(self) -> None: ...

    def read(self) -> dict[str, Any]: ...

    def close(self) -> None: ...


def _finite6(vals: Optional[Sequence[float]], default: float = 0.0) -> list[float]:
    out: list[float] = []
    src = list(vals or [])
    for i in range(6):
        try:
            v = float(src[i]) if i < len(src) else default
        except (TypeError, ValueError):
            v = default
        if not math.isfinite(v):
            v = default
        out.append(v)
    return out


class MockFeedback:
    """Follows nominal command stream with optional lag / noise / faults.

    `commands` must be the same stream the session is playing (joints_rad / positions).
    """

    def __init__(
        self,
        commands: Sequence[dict[str, Any]],
        *,
        lag_s: float = 0.0,
        noise_rad: float = 0.0,
        tick_hz: float = 50.0,
        inject_estop_at_s: Optional[float] = None,
        inject_protective_at_s: Optional[float] = None,
        drop_after_s: Optional[float] = None,
    ) -> None:
        self._cmds = [c for c in commands if _cmd_q(c) is not None]
        self.lag_s = max(0.0, float(lag_s))
        self.noise_rad = max(0.0, float(noise_rad))
        self.tick_hz = max(1.0, float(tick_hz))
        self.inject_estop_at_s = inject_estop_at_s
        self.inject_protective_at_s = inject_protective_at_s
        self.drop_after_s = drop_after_s
        self._t0: Optional[float] = None
        self._lock = threading.Lock()
        self._last: Optional[dict[str, Any]] = None
        self._closed = False

    def start(self) -> None:
        with self._lock:
            self._t0 = time.monotonic()
            self._closed = False
            self._last = None

    def read(self) -> dict[str, Any]:
        with self._lock:
            if self._closed:
                return {
                    "ok": False,
                    "lost": True,
                    "q_rad": [0.0] * 6,
                    "t_wall": 0.0,
                    "robot_mode": "unknown",
                    "protective_stop": False,
                    "estop": False,
                    "in_limits": True,
                }
            t0 = self._t0 if self._t0 is not None else time.monotonic()
            self._t0 = t0
        wall = time.monotonic() - t0
        if self.drop_after_s is not None and wall >= float(self.drop_after_s):
            return {
                "ok": False,
                "lost": True,
                "q_rad": list((self._last or {}).get("q_rad") or [0.0] * 6),
                "t_wall": wall,
                "robot_mode": "lost",
                "protective_stop": False,
                "estop": False,
                "in_limits": True,
            }

        t_query = max(0.0, wall - self.lag_s)
        q = _interp_cmd_q(self._cmds, t_query)
        if self.noise_rad > 0:
            # Deterministic tiny dither from wall time (no RNG dependency).
            for j in range(6):
                q[j] += self.noise_rad * math.sin(wall * (7.0 + j) + j)

        estop = bool(
            self.inject_estop_at_s is not None and wall >= float(self.inject_estop_at_s)
        )
        protective = bool(
            self.inject_protective_at_s is not None
            and wall >= float(self.inject_protective_at_s)
        )
        mode = "running"
        if estop:
            mode = "estop"
        elif protective:
            mode = "protective_stop"

        frame = {
            "ok": True,
            "lost": False,
            "q_rad": q,
            "t_wall": wall,
            "t_nom_followed": t_query,
            "robot_mode": mode,
            "protective_stop": protective,
            "estop": estop,
            "in_limits": True,
        }
        self._last = frame
        return frame

    def close(self) -> None:
        with self._lock:
            self._closed = True


class RtsiFeedbackStub:
    """Placeholder until elite_cs_sdk RtsiIOInterface is wired."""

    def __init__(self, *, message: str = "RTSI feedback not wired") -> None:
        self.message = message

    def start(self) -> None:
        raise RuntimeError(self.message)

    def read(self) -> dict[str, Any]:
        raise RuntimeError(self.message)

    def close(self) -> None:
        return


def _cmd_q(cmd: dict[str, Any]) -> Optional[list[float]]:
    for key in ("joints_rad", "positions", "positions_rad"):
        if cmd.get(key) is not None:
            return _finite6(cmd.get(key))
    return None


def _cmd_t(cmd: dict[str, Any]) -> float:
    try:
        return float(cmd.get("t") or 0.0)
    except (TypeError, ValueError):
        return 0.0


def _interp_cmd_q(cmds: Sequence[dict[str, Any]], t: float) -> list[float]:
    if not cmds:
        return [0.0] * 6
    if t <= _cmd_t(cmds[0]):
        return list(_cmd_q(cmds[0]) or [0.0] * 6)
    if t >= _cmd_t(cmds[-1]):
        return list(_cmd_q(cmds[-1]) or [0.0] * 6)
    for i in range(1, len(cmds)):
        t0 = _cmd_t(cmds[i - 1])
        t1 = _cmd_t(cmds[i])
        if t <= t1 or i == len(cmds) - 1:
            q0 = _cmd_q(cmds[i - 1]) or [0.0] * 6
            q1 = _cmd_q(cmds[i]) or q0
            if t1 <= t0 + 1e-12:
                return list(q1)
            a = (t - t0) / (t1 - t0)
            return [q0[j] + a * (q1[j] - q0[j]) for j in range(6)]
    return list(_cmd_q(cmds[-1]) or [0.0] * 6)
