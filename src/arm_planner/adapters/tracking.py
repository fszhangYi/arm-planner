"""Shared tracking analysis + pull/push session helpers.

Planning service never talks to the robot. The arm client owns RTSI/write;
this module only compares nominal command streams vs measured samples.
"""

from __future__ import annotations

import math
import threading
import time
import uuid
from typing import Any, Optional, Sequence

from arm_planner.adapters.feedback import _cmd_q, _cmd_t
from arm_planner.adapters.session import DEFAULT_THRESHOLDS, _interp_stream


def nominal_from_commands(commands: Sequence[dict[str, Any]]) -> list[dict[str, Any]]:
    """Extract comparable nominal samples from an adapter command stream."""
    out: list[dict[str, Any]] = []
    for c in commands:
        op = str(c.get("op") or "")
        if op not in {"writeServoj", "writeTrajectoryPoint", "tt_add_joint"}:
            continue
        q = _cmd_q(c)
        if q is None:
            continue
        out.append(
            {
                "t": round(_cmd_t(c), 6),
                "q_rad": [round(x, 6) for x in q],
                "q_deg": [round(math.degrees(x), 4) for x in q],
                "op": op,
                "i": c.get("i"),
                "cmd_i": c.get("i"),
            }
        )
    return out


def _meas_q(frame: dict[str, Any]) -> Optional[list[float]]:
    for key in ("q_rad", "joints_rad", "q_meas_rad", "positions"):
        if frame.get(key) is not None:
            vals = list(frame.get(key) or [])
            out: list[float] = []
            for i in range(6):
                try:
                    v = float(vals[i]) if i < len(vals) else 0.0
                except (TypeError, ValueError):
                    v = 0.0
                if not math.isfinite(v):
                    v = 0.0
                out.append(v)
            return out
    return None


def _meas_t(frame: dict[str, Any], fallback: float = 0.0) -> float:
    for key in ("t", "t_nom", "t_client", "t_wall"):
        if frame.get(key) is not None:
            try:
                return float(frame[key])
            except (TypeError, ValueError):
                continue
    return float(fallback)


def analyze_tracking(
    nominal: Sequence[dict[str, Any]],
    measured: Sequence[dict[str, Any]],
    *,
    thresholds: Optional[dict[str, Any]] = None,
    stop_reason: Optional[str] = None,
    meta: Optional[dict[str, Any]] = None,
) -> dict[str, Any]:
    """Compare measured samples to nominal stream; pure function, no hardware."""
    thr = dict(DEFAULT_THRESHOLDS)
    if thresholds:
        for k, v in thresholds.items():
            if v is not None:
                thr[str(k)] = v
    e_max = math.radians(float(thr.get("e_max_deg") or 3.0))
    lag_max = float(thr.get("lag_max_s") or 0.2)
    debounce = max(1, int(thr.get("fault_debounce") or 3))

    cmds = [
        {
            "t": float(n.get("t") or 0.0),
            "joints_rad": list(n.get("q_rad") or []),
            "op": n.get("op") or "writeServoj",
            "i": n.get("i"),
        }
        for n in nominal
        if n.get("q_rad") is not None
    ]
    duration = max((_cmd_t(c) for c in cmds), default=0.0) if cmds else 0.0

    peak_e = 0.0
    over = 0
    ticks = 0
    lag_strikes = 0
    max_lag = 0.0
    fault: Optional[str] = None
    samples_out: list[dict[str, Any]] = []
    last_good_t = 0.0

    for idx, fr in enumerate(measured):
        q_m = _meas_q(fr)
        if q_m is None:
            continue
        t = _meas_t(fr, fallback=float(idx) * 0.02)
        if fr.get("estop"):
            fault = fault or "ESTOP"
        if fr.get("protective_stop"):
            fault = fault or "PROTECTIVE_STOP"

        q_cmd = _interp_stream(cmds, min(duration, t)) if cmds else [0.0] * 6
        e = [abs(q_m[j] - q_cmd[j]) for j in range(6)]
        e_now = max(e) if e else 0.0
        peak_e = max(peak_e, e_now)

        # lag proxy: if client provides t_nom_followed use it; else 0 when on-time
        if fr.get("t_nom_followed") is not None:
            try:
                lag = max(0.0, t - float(fr["t_nom_followed"]))
            except (TypeError, ValueError):
                lag = 0.0
        elif fr.get("lag_s") is not None:
            try:
                lag = max(0.0, float(fr["lag_s"]))
            except (TypeError, ValueError):
                lag = 0.0
        else:
            lag = 0.0
        max_lag = max(max_lag, lag)

        behind = e_now > e_max or lag > lag_max
        if behind:
            over += 1
            lag_strikes += 1
            if lag_strikes >= debounce and fault is None:
                fault = "TRACKING_LAG"
        else:
            lag_strikes = 0
            last_good_t = t

        ticks += 1
        if len(samples_out) < 24 or idx >= len(measured) - 4:
            samples_out.append(
                {
                    "t": round(t, 4),
                    "e_q_max_deg": round(math.degrees(e_now), 3),
                    "lag_s": round(lag, 4),
                    "behind_ok": not behind,
                    "q_meas_deg": [round(math.degrees(x), 3) for x in q_m],
                    "q_cmd_deg": [round(math.degrees(x), 3) for x in q_cmd],
                }
            )

    finished = bool(cmds) and last_good_t >= duration * 0.98 and fault is None
    reason = stop_reason or fault or ("DONE" if finished else "INCOMPLETE")
    ok = reason == "DONE" and fault is None

    return {
        "ok": ok,
        "stop_reason": reason,
        "fault": fault,
        "n_nominal": len(cmds),
        "n_measured": ticks,
        "duration_s": round(duration, 4),
        "peak_e_q_max_deg": round(math.degrees(peak_e), 3),
        "max_lag_s": round(max_lag, 4),
        "over_tick_ratio": round(over / max(1, ticks), 4),
        "thresholds": {
            "e_max_deg": float(thr.get("e_max_deg") or 3.0),
            "lag_max_s": lag_max,
            "fault_debounce": debounce,
        },
        "samples": samples_out,
        "meta": dict(meta or {}),
    }


class TrackingSessionStore:
    """In-memory push-mode sessions (telemetry inbox + nominal)."""

    def __init__(self) -> None:
        self._lock = threading.RLock()
        self._sessions: dict[str, dict[str, Any]] = {}

    def create(
        self,
        *,
        nominal: Sequence[dict[str, Any]],
        commands: Optional[Sequence[dict[str, Any]]] = None,
        adapter_id: str = "cs66_servoj",
        thresholds: Optional[dict[str, Any]] = None,
        meta: Optional[dict[str, Any]] = None,
    ) -> dict[str, Any]:
        sid = uuid.uuid4().hex[:12]
        with self._lock:
            self._sessions[sid] = {
                "session_id": sid,
                "mode": "push",
                "phase": "open",
                "adapter_id": adapter_id,
                "created_at": time.time(),
                "nominal": list(nominal),
                "commands": list(commands or []),
                "measured": [],
                "thresholds": dict(thresholds or {}),
                "meta": dict(meta or {}),
                "report": None,
            }
            return self.snapshot(sid)  # type: ignore[return-value]

    def get(self, session_id: str) -> Optional[dict[str, Any]]:
        with self._lock:
            return self._sessions.get(session_id)

    def snapshot(self, session_id: str) -> Optional[dict[str, Any]]:
        with self._lock:
            s = self._sessions.get(session_id)
            if not s:
                return None
            return {
                "session_id": s["session_id"],
                "mode": s["mode"],
                "phase": s["phase"],
                "adapter_id": s["adapter_id"],
                "n_nominal": len(s["nominal"]),
                "n_measured": len(s["measured"]),
                "thresholds": dict(s["thresholds"]),
                "report": s.get("report"),
                "meta": dict(s.get("meta") or {}),
            }

    def append_telemetry(
        self, session_id: str, frames: Sequence[dict[str, Any]]
    ) -> dict[str, Any]:
        with self._lock:
            s = self._sessions.get(session_id)
            if not s:
                raise KeyError(session_id)
            if s["phase"] not in {"open", "streaming"}:
                raise RuntimeError(f"session phase={s['phase']} 不可再写入遥测")
            s["phase"] = "streaming"
            for fr in frames:
                if isinstance(fr, dict):
                    s["measured"].append(dict(fr))
            return self.snapshot(session_id)  # type: ignore[return-value]

    def complete(
        self,
        session_id: str,
        *,
        stop_reason: Optional[str] = None,
        extra_measured: Optional[Sequence[dict[str, Any]]] = None,
    ) -> dict[str, Any]:
        with self._lock:
            s = self._sessions.get(session_id)
            if not s:
                raise KeyError(session_id)
            if extra_measured:
                for fr in extra_measured:
                    if isinstance(fr, dict):
                        s["measured"].append(dict(fr))
            report = analyze_tracking(
                s["nominal"],
                s["measured"],
                thresholds=s.get("thresholds"),
                stop_reason=stop_reason,
                meta={"session_id": session_id, "mode": "push", **(s.get("meta") or {})},
            )
            s["report"] = report
            s["phase"] = "done"
            out = self.snapshot(session_id)
            assert out is not None
            out["report"] = report
            return out


_STORE = TrackingSessionStore()


def get_tracking_store() -> TrackingSessionStore:
    return _STORE
