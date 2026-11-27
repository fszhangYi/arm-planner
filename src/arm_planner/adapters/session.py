"""Open-loop play session with tracking monitor and fault stop."""

from __future__ import annotations

import math
import threading
import time
import uuid
from collections import deque
from typing import Any, Optional, Sequence

from arm_planner.adapters.feedback import FeedbackSource, MockFeedback, _cmd_q, _cmd_t
from arm_planner.adapters.sink import CommandSink, MockSink


DEFAULT_THRESHOLDS: dict[str, Any] = {
    "e_max_deg": 3.0,
    "lag_max_s": 0.2,
    "fault_debounce": 3,
    "fb_timeout_s": 0.5,
    "session_timeout_s": 0.0,  # 0 = duration + margin
    "tick_hz": 50.0,
}


class ExecutionSession:
    """Play a translated command stream while comparing measured feedback."""

    def __init__(self) -> None:
        self._lock = threading.RLock()
        self._thread: Optional[threading.Thread] = None
        self._stop_evt = threading.Event()
        self._subscribers: list[deque[dict[str, Any]]] = []
        self.status: dict[str, Any] = {
            "running": False,
            "session_id": None,
            "phase": "idle",
        }
        self._sink: Optional[CommandSink] = None
        self._fb: Optional[FeedbackSource] = None

    def is_running(self) -> bool:
        with self._lock:
            return bool(self.status.get("running"))

    def subscribe(self, maxlen: int = 256) -> deque[dict[str, Any]]:
        q: deque[dict[str, Any]] = deque(maxlen=maxlen)
        with self._lock:
            self._subscribers.append(q)
            snap = dict(self.status)
        q.append({"type": "status", "payload": snap})
        return q

    def unsubscribe(self, q: deque[dict[str, Any]]) -> None:
        with self._lock:
            if q in self._subscribers:
                self._subscribers.remove(q)

    def get_status(self) -> dict[str, Any]:
        with self._lock:
            return dict(self.status)

    def stop(self, reason: str = "USER_ABORT") -> dict[str, Any]:
        self._stop_evt.set()
        sink = self._sink
        if sink is not None:
            try:
                sink.stop(reason)
            except Exception:
                pass
        # Wait briefly for worker to finish.
        th = self._thread
        if th is not None and th.is_alive() and th is not threading.current_thread():
            th.join(timeout=2.0)
        with self._lock:
            if self.status.get("running"):
                self.status["running"] = False
                self.status["phase"] = "stopped"
                self.status["stop_reason"] = reason
            return dict(self.status)

    def start(
        self,
        *,
        commands: Sequence[dict[str, Any]],
        adapter_id: str,
        dry_run: bool = True,
        thresholds: Optional[dict[str, Any]] = None,
        mock: Optional[dict[str, Any]] = None,
        meta: Optional[dict[str, Any]] = None,
        joint_limits_rad: Optional[Sequence[tuple[float, float]]] = None,
    ) -> dict[str, Any]:
        with self._lock:
            if self.status.get("running"):
                raise RuntimeError("已有执行会话在运行，请先 stop")
            cmds = [
                c
                for c in commands
                if str(c.get("op") or "")
                in {"writeServoj", "writeTrajectoryPoint"}
                and _cmd_q(c) is not None
            ]
            if not cmds:
                raise ValueError("命令流为空，无法 play")

            thr = dict(DEFAULT_THRESHOLDS)
            if thresholds:
                for k, v in thresholds.items():
                    if v is not None:
                        thr[str(k)] = v
            mock_opts = dict(mock or {})
            session_id = uuid.uuid4().hex[:12]
            duration = max((_cmd_t(c) for c in cmds), default=0.0)

            if not dry_run:
                raise RuntimeError(
                    "真机 play 尚未接线（Elite RTSI/Sink stub）；请使用 dry_run=true"
                )

            sink: CommandSink = MockSink(
                send_delay_s=float(mock_opts.get("send_delay_s") or 0.0)
            )
            fb: FeedbackSource = MockFeedback(
                cmds,
                lag_s=float(mock_opts.get("lag_s") or 0.0),
                noise_rad=float(mock_opts.get("noise_rad") or 0.0),
                tick_hz=float(thr.get("tick_hz") or 50.0),
                inject_estop_at_s=mock_opts.get("inject_estop_at_s"),
                inject_protective_at_s=mock_opts.get("inject_protective_at_s"),
                drop_after_s=mock_opts.get("drop_after_s"),
            )
            self._sink = sink
            self._fb = fb
            self._stop_evt.clear()
            self.status = {
                "running": True,
                "session_id": session_id,
                "phase": "starting",
                "adapter_id": adapter_id,
                "dry_run": True,
                "n_cmd": len(cmds),
                "duration_s": duration,
                "thresholds": thr,
                "stop_reason": None,
                "ok": None,
                "tick": None,
                "report": None,
            }

        sink.start({"adapter_id": adapter_id, "session_id": session_id, **(meta or {})})
        fb.start()

        def worker() -> None:
            self._run_loop(
                cmds=cmds,
                sink=sink,
                fb=fb,
                thr=thr,
                duration=duration,
                joint_limits_rad=joint_limits_rad,
                session_id=session_id,
            )

        self._thread = threading.Thread(
            target=worker, name=f"exec-session-{session_id}", daemon=True
        )
        self._thread.start()
        return self.get_status()

    def _emit(self, event: dict[str, Any]) -> None:
        with self._lock:
            subs = list(self._subscribers)
            if event.get("type") == "tick":
                self.status["tick"] = event.get("payload")
                self.status["phase"] = "running"
            elif event.get("type") == "fault":
                self.status["phase"] = "fault"
                self.status["stop_reason"] = (event.get("payload") or {}).get("code")
            elif event.get("type") == "done":
                payload = event.get("payload") or {}
                self.status["running"] = False
                self.status["phase"] = "done"
                self.status["ok"] = payload.get("ok")
                self.status["stop_reason"] = payload.get("stop_reason")
                self.status["report"] = payload
                self.status["tick"] = payload.get("last_tick")
        for q in subs:
            try:
                q.append(event)
            except Exception:
                pass

    def _run_loop(
        self,
        *,
        cmds: list[dict[str, Any]],
        sink: CommandSink,
        fb: FeedbackSource,
        thr: dict[str, Any],
        duration: float,
        joint_limits_rad: Optional[Sequence[tuple[float, float]]],
        session_id: str,
    ) -> None:
        tick_hz = float(thr.get("tick_hz") or 50.0)
        dt = 1.0 / max(1.0, tick_hz)
        e_max = math.radians(float(thr.get("e_max_deg") or 3.0))
        lag_max = float(thr.get("lag_max_s") or 0.2)
        debounce = max(1, int(thr.get("fault_debounce") or 3))
        fb_timeout = float(thr.get("fb_timeout_s") or 0.5)
        session_timeout = float(thr.get("session_timeout_s") or 0.0)
        if session_timeout <= 0:
            session_timeout = duration + max(1.0, 0.25 * duration) + lag_max + 1.0

        peak_e = 0.0
        over_count = 0
        ticks_total = 0
        lag_strikes = 0
        stop_reason = "DONE"
        ok = True
        last_tick: Optional[dict[str, Any]] = None
        cmd_i = 0
        t0 = time.monotonic()
        next_send_t = _cmd_t(cmds[0]) if cmds else 0.0

        try:
            while not self._stop_evt.is_set():
                wall = time.monotonic() - t0
                if wall > session_timeout:
                    stop_reason = "CMD_TIMEOUT"
                    ok = False
                    break

                # Emit commands whose nominal time has arrived.
                while cmd_i < len(cmds) and _cmd_t(cmds[cmd_i]) <= wall + 1e-9:
                    sink.send(cmds[cmd_i])
                    cmd_i += 1
                    if cmd_i < len(cmds):
                        next_send_t = _cmd_t(cmds[cmd_i])

                fb_frame = fb.read()
                if not fb_frame.get("ok") or fb_frame.get("lost"):
                    # Grace: allow brief startup; after fb_timeout treat as lost.
                    if wall > fb_timeout:
                        stop_reason = "FB_LOST"
                        ok = False
                        self._emit(
                            {
                                "type": "fault",
                                "payload": {"code": "FB_LOST", "t_wall": wall},
                            }
                        )
                        break
                    time.sleep(dt)
                    continue

                if fb_frame.get("estop"):
                    stop_reason = "ESTOP"
                    ok = False
                    self._emit(
                        {
                            "type": "fault",
                            "payload": {"code": "ESTOP", "t_wall": wall},
                        }
                    )
                    break
                if fb_frame.get("protective_stop"):
                    stop_reason = "PROTECTIVE_STOP"
                    ok = False
                    self._emit(
                        {
                            "type": "fault",
                            "payload": {
                                "code": "PROTECTIVE_STOP",
                                "t_wall": wall,
                            },
                        }
                    )
                    break

                q_meas = list(fb_frame.get("q_rad") or [0.0] * 6)
                t_nom = min(duration, wall)
                q_cmd = _interp_stream(cmds, t_nom)
                e = [abs(q_meas[j] - q_cmd[j]) for j in range(6)]
                e_max_now = max(e) if e else 0.0
                peak_e = max(peak_e, e_max_now)
                # lag: how far measured phase trails wall/nominal
                lag_s = max(0.0, wall - float(fb_frame.get("t_nom_followed", t_nom)))
                behind = e_max_now > e_max or lag_s > lag_max
                if behind:
                    lag_strikes += 1
                    over_count += 1
                else:
                    lag_strikes = 0

                limit_hit = False
                if joint_limits_rad is not None and len(joint_limits_rad) >= 6:
                    for j in range(6):
                        lo, hi = joint_limits_rad[j]
                        if q_meas[j] < float(lo) - 1e-6 or q_meas[j] > float(hi) + 1e-6:
                            limit_hit = True
                            break
                if limit_hit:
                    stop_reason = "JOINT_LIMIT"
                    ok = False
                    self._emit(
                        {
                            "type": "fault",
                            "payload": {"code": "JOINT_LIMIT", "t_wall": wall},
                        }
                    )
                    break

                ticks_total += 1
                last_tick = {
                    "t_wall": round(wall, 4),
                    "t_nom": round(t_nom, 4),
                    "cmd_i": cmd_i,
                    "n_cmd": len(cmds),
                    "progress": round(cmd_i / max(1, len(cmds)), 4),
                    "e_q_deg": [round(math.degrees(x), 3) for x in e],
                    "e_q_max_deg": round(math.degrees(e_max_now), 3),
                    "lag_s": round(lag_s, 4),
                    "behind_ok": not behind,
                    "robot_mode": fb_frame.get("robot_mode"),
                    "protective_stop": bool(fb_frame.get("protective_stop")),
                    "estop": bool(fb_frame.get("estop")),
                    "in_limits": not limit_hit,
                    "q_meas_deg": [round(math.degrees(x), 3) for x in q_meas],
                    "q_cmd_deg": [round(math.degrees(x), 3) for x in q_cmd],
                }
                self._emit({"type": "tick", "payload": last_tick})

                if lag_strikes >= debounce:
                    stop_reason = "TRACKING_LAG"
                    ok = False
                    self._emit(
                        {
                            "type": "fault",
                            "payload": {
                                "code": "TRACKING_LAG",
                                "t_wall": wall,
                                "e_q_max_deg": last_tick["e_q_max_deg"],
                                "lag_s": last_tick["lag_s"],
                            },
                        }
                    )
                    break

                if cmd_i >= len(cmds) and wall >= duration + lag_max:
                    stop_reason = "DONE"
                    ok = True
                    break

                time.sleep(dt)
            else:
                # stop_evt set
                if stop_reason == "DONE":
                    stop_reason = "USER_ABORT"
                    ok = False
        except Exception as exc:
            stop_reason = "ERROR"
            ok = False
            self._emit(
                {
                    "type": "fault",
                    "payload": {"code": "ERROR", "message": str(exc)},
                }
            )
        finally:
            try:
                sink.stop(stop_reason)
            except Exception:
                pass
            try:
                fb.close()
            except Exception:
                pass
            report = {
                "ok": ok,
                "stop_reason": stop_reason,
                "session_id": session_id,
                "n_cmd": len(cmds),
                "cmd_sent": cmd_i,
                "finished": cmd_i >= len(cmds) and stop_reason == "DONE",
                "peak_e_q_max_deg": round(math.degrees(peak_e), 3),
                "over_tick_ratio": round(
                    over_count / max(1, ticks_total), 4
                ),
                "ticks": ticks_total,
                "duration_s": duration,
                "elapsed_s": round(time.monotonic() - t0, 4),
                "last_tick": last_tick,
            }
            self._emit({"type": "done", "payload": report})


def _interp_stream(cmds: Sequence[dict[str, Any]], t: float) -> list[float]:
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


# Module-level singleton used by PlanningService
_SESSION = ExecutionSession()


def get_execution_session() -> ExecutionSession:
    return _SESSION
