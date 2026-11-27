"""Elite CS66 execution adapter: TimedTrajectory → writeServoj command stream.

Preview/translation only talks to in-memory trajectory data. Live play reuses the
same command stream shape that ``sensors.drivers.arm.cs_write`` expects
(``joints_rad`` + ``servoj_once``), but live hardware is gated until confirmed.
"""

from __future__ import annotations

import math
from typing import Any, Optional, Sequence

from arm_planner.types import TimedTrajectory, TrajectorySample


def _finite6(q: Sequence[float]) -> list[float]:
    out = [float(x) for x in list(q)[:6]]
    if len(out) < 6:
        raise ValueError(f"need 6 joints, got {len(out)}")
    if any(not math.isfinite(x) for x in out):
        raise ValueError("non-finite joint value")
    return out


def _apply_machine_map(
    q_model: Sequence[float],
    *,
    offset: Sequence[float],
    signs: Sequence[float],
) -> list[float]:
    """Model joint rad → machine joint rad (offset + per-axis sign)."""
    return [
        float(signs[i]) * float(q_model[i]) + float(offset[i]) for i in range(6)
    ]


def _lerp_sample(
    samples: list[TrajectorySample], t: float
) -> tuple[list[float], list[float], list[float]]:
    """Linear interpolate q/qd/qdd on the timed polyline."""
    if not samples:
        raise ValueError("empty samples")
    if t <= samples[0].t:
        s = samples[0]
        return list(s.q), list(s.qd), list(s.qdd)
    if t >= samples[-1].t:
        s = samples[-1]
        return list(s.q), list(s.qd), list(s.qdd)
    # binary search
    lo, hi = 0, len(samples) - 1
    while hi - lo > 1:
        mid = (lo + hi) // 2
        if samples[mid].t <= t:
            lo = mid
        else:
            hi = mid
    a, b = samples[lo], samples[hi]
    dt = float(b.t - a.t)
    alpha = 0.0 if dt <= 1e-12 else (t - a.t) / dt
    q = [(1.0 - alpha) * a.q[i] + alpha * b.q[i] for i in range(len(a.q))]
    qd = [(1.0 - alpha) * a.qd[i] + alpha * b.qd[i] for i in range(len(a.qd))]
    qdd = [(1.0 - alpha) * a.qdd[i] + alpha * b.qdd[i] for i in range(len(a.qdd))]
    return q, qd, qdd


class Cs66ServojAdapter:
    """CS66 ExternalControl + writeServoj streaming adapter."""

    id = "cs66_servoj"
    label = "Elite CS66 · writeServoj"
    vendor = "elite_cs"

    def __init__(
        self,
        *,
        servoj_time: float = 0.008,
        servoj_lookahead_time: float = 0.1,
        servoj_gain: int = 300,
        servoj_timeout_ms: int = 2000,
        stream_max_rad_s: float = 0.5,
        joint_offset_rad: Optional[Sequence[float]] = None,
        joint_signs: Optional[Sequence[float]] = None,
        robot_ip: str = "10.111.34.201",
        primary_port: int = 30001,
        require_rtsi: bool = True,
    ) -> None:
        self.servoj_time = max(0.004, float(servoj_time))
        self.servoj_lookahead_time = float(servoj_lookahead_time)
        self.servoj_gain = int(servoj_gain)
        self.servoj_timeout_ms = int(servoj_timeout_ms)
        self.stream_max_rad_s = max(1e-3, float(stream_max_rad_s))
        self.joint_offset_rad = [
            float(x) for x in (joint_offset_rad or [0.0] * 6)[:6]
        ]
        while len(self.joint_offset_rad) < 6:
            self.joint_offset_rad.append(0.0)
        self.joint_signs = [float(x) for x in (joint_signs or [1.0] * 6)[:6]]
        while len(self.joint_signs) < 6:
            self.joint_signs.append(1.0)
        self.robot_ip = str(robot_ip)
        self.primary_port = int(primary_port)
        self.require_rtsi = bool(require_rtsi)

    def describe(self) -> dict[str, Any]:
        return {
            "protocol": "Elite CS ExternalControl + writeServoj",
            "sdk": "elite_cs_sdk.EliteDriver.writeServoj",
            "sensors_driver": "sensors.drivers.arm.cs_write (arm_cs_write)",
            "units": "rad",
            "ports": {
                "primary": self.primary_port,
                "rtsi": 30004,
                "reverse": [50001, 50003, 50004],
            },
            "servoj_time": self.servoj_time,
            "servoj_lookahead_time": self.servoj_lookahead_time,
            "servoj_gain": self.servoj_gain,
            "servoj_timeout_ms": self.servoj_timeout_ms,
            "stream_max_rad_s": self.stream_max_rad_s,
            "joint_offset_rad": list(self.joint_offset_rad),
            "joint_signs": list(self.joint_signs),
            "robot_ip": self.robot_ip,
            "require_rtsi": self.require_rtsi,
            "live_ready": False,
            "notes": [
                "规划 TimedTrajectory 先重采样到 servoj_time 网格",
                "模型关节经 offset/signs 映射为机台关节后再下发",
                "预览不连真机；真机需 Connect→RTSI→Arm 后再 play",
            ],
        }

    def translate(
        self,
        traj: TimedTrajectory,
        *,
        include_commands: bool = True,
        max_commands: int = 80,
        seed_joints_rad: Optional[Sequence[float]] = None,
        **_opts: Any,
    ) -> dict[str, Any]:
        if traj is None or not traj.samples:
            raise ValueError("尚无时间轨迹采样可翻译")

        samples = list(traj.samples)
        duration = float(traj.duration if traj.duration > 0 else samples[-1].t)
        dt = self.servoj_time
        n_steps = max(1, int(math.ceil(duration / dt)) + 1)

        # Build dense servoj targets on controller timebase.
        machine_qs: list[list[float]] = []
        times: list[float] = []
        warnings: list[str] = []
        rate_hits = 0
        max_speed = 0.0

        prev_m: Optional[list[float]] = None
        for i in range(n_steps):
            t = min(duration, i * dt)
            q_model, _qd, _qdd = _lerp_sample(samples, t)
            q_m = _apply_machine_map(
                _finite6(q_model),
                offset=self.joint_offset_rad,
                signs=self.joint_signs,
            )
            if prev_m is not None:
                step_dt = max(dt, 1e-6)
                speeds = [abs(q_m[j] - prev_m[j]) / step_dt for j in range(6)]
                peak = max(speeds) if speeds else 0.0
                max_speed = max(max_speed, peak)
                if peak > self.stream_max_rad_s + 1e-9:
                    rate_hits += 1
            machine_qs.append(q_m)
            times.append(t)
            prev_m = q_m

        if rate_hits:
            warnings.append(
                f"{rate_hits} 个相邻 servoj 步 |Δq|/dt 超过 stream_max_rad_s="
                f"{self.stream_max_rad_s:.3f}（控制器可能忽略过快步进；"
                "请降速或减小 densify/dt）"
            )

        # Optional seed continuity check (e.g. measured RTSI).
        seed_gap_rad = None
        if seed_joints_rad is not None:
            seed = _finite6(seed_joints_rad)
            seed_m = _apply_machine_map(
                seed, offset=self.joint_offset_rad, signs=self.joint_signs
            )
            d = math.sqrt(
                sum((machine_qs[0][j] - seed_m[j]) ** 2 for j in range(6))
            )
            seed_gap_rad = d
            if d > math.radians(35.0):
                warnings.append(
                    f"轨迹首点相对 seed 偏离 {math.degrees(d):.1f}° "
                    "（真机下发前应先短斜坡靠拢，禁止盲跳）"
                )

        cv = traj.collision_verify or {}
        if cv and cv.get("ok") is False:
            warnings.append(
                "collision_verify 未通过：预览仍可查看翻译，"
                "真机 play 默认应拒绝"
            )

        preamble = [
            {
                "op": "connect",
                "robot_ip": self.robot_ip,
                "primary_port": self.primary_port,
                "require_rtsi": self.require_rtsi,
            },
            {"op": "powerOn"},
            {"op": "brakeRelease"},
            {"op": "sendExternalControlScript"},
            {
                "op": "arm",
                "note": "需 RTSI measured joints 作种子；写入 _last_cmd",
            },
        ]

        # Full command stream (in memory); UI gets head+tail unless max is large.
        stream: list[dict[str, Any]] = []
        for i, (t, q_m) in enumerate(zip(times, machine_qs)):
            prev = machine_qs[i - 1] if i else list(q_m)
            stream.append(
                {
                    "i": i,
                    "t": round(float(t), 6),
                    "op": "writeServoj",
                    "servoj_once": True,
                    "joints_rad": [round(x, 6) for x in q_m],
                    "joints_deg": [round(math.degrees(x), 4) for x in q_m],
                    "reference_joints_rad": [round(x, 6) for x in prev],
                    "timeout_ms": int(self.servoj_timeout_ms),
                    "servoj_time": self.servoj_time,
                    "lookahead_time": self.servoj_lookahead_time,
                    "gain": self.servoj_gain,
                }
            )
        stream.append(
            {
                "i": len(stream),
                "t": round(duration, 6),
                "op": "writeIdle",
                "note": "保持 reverse 通道；随后可 disarm/stopj",
            }
        )

        # Mapping example: first planner sample → first servoj
        s0 = samples[0]
        map_example = {
            "planner_q_rad": [round(float(x), 6) for x in s0.q[:6]],
            "planner_q_deg": [round(math.degrees(float(x)), 4) for x in s0.q[:6]],
            "machine_q_rad": [round(x, 6) for x in machine_qs[0]],
            "machine_q_deg": [round(math.degrees(x), 4) for x in machine_qs[0]],
            "formula": "q_machine[i] = sign[i] * q_model[i] + offset[i]",
            "joint_offset_rad": list(self.joint_offset_rad),
            "joint_signs": list(self.joint_signs),
        }

        # Origin trajectory peak |qd| (nominal from timing).
        peak_qd = 0.0
        for s in samples:
            for v in s.qd[:6]:
                peak_qd = max(peak_qd, abs(float(v)))

        # Aligned snapshots: same t → origin (model q/qd/qdd) vs adapted (machine q only).
        n_align = min(8, max(2, len(machine_qs)))
        align_idxs = (
            [0]
            if n_align == 1
            else [
                int(round(k * (len(machine_qs) - 1) / (n_align - 1)))
                for k in range(n_align)
            ]
        )
        aligned: list[dict[str, Any]] = []
        for idx in align_idxs:
            t = times[idx]
            q_o, qd_o, qdd_o = _lerp_sample(samples, t)
            q_o6 = _finite6(q_o)
            qd_o6 = _finite6(qd_o)
            qdd_o6 = _finite6(qdd_o)
            q_m = machine_qs[idx]
            q_m_from_model = _apply_machine_map(
                q_o6, offset=self.joint_offset_rad, signs=self.joint_signs
            )
            dq = [q_m[j] - q_m_from_model[j] for j in range(6)]
            aligned.append(
                {
                    "t": round(float(t), 6),
                    "origin": {
                        "q_deg": [round(math.degrees(x), 3) for x in q_o6],
                        "qd_deg_s": [round(math.degrees(x), 3) for x in qd_o6],
                        "qdd_deg_s2": [round(math.degrees(x), 2) for x in qdd_o6],
                        "has_qd": True,
                        "has_qdd": True,
                    },
                    "adapted": {
                        "q_deg": [round(math.degrees(x), 3) for x in q_m],
                        "qd_deg_s": None,
                        "qdd_deg_s2": None,
                        "has_qd": False,
                        "has_qdd": False,
                        "op": "writeServoj",
                    },
                    "map_residual_deg": [
                        round(math.degrees(x), 4) for x in dq
                    ],
                }
            )

        source = {
            "job_id": traj.job_id,
            "method": traj.method,
            "planner_dt": float(traj.dt),
            "planner_n_samples": int(traj.n_samples),
            "planner_duration": float(traj.duration),
            "path_waypoints": int(traj.path_waypoints),
            "densified_waypoints": int(traj.densified_waypoints),
            "collision_verify_ok": None
            if not cv
            else bool(cv.get("ok")),
            "peak_qd_rad_s": round(peak_qd, 6),
            "fields": ["t", "q", "qd", "qdd"],
        }

        summary = {
            "adapter_id": self.id,
            "target": "EliteDriver.writeServoj",
            "servoj_dt": dt,
            "n_servoj": len(machine_qs),
            "n_stream_ops": len(stream),
            "duration_s": duration,
            "peak_joint_speed_rad_s": round(max_speed, 6),
            "stream_max_rad_s": self.stream_max_rad_s,
            "rate_limit_hits": rate_hits,
            "seed_gap_rad": None
            if seed_gap_rad is None
            else round(float(seed_gap_rad), 6),
            "resample_ratio": round(
                (len(machine_qs) / max(1, traj.n_samples)), 3
            ),
            "fields": ["t", "joints_rad"],
            "drops": ["qd", "qdd"],
        }

        compare = {
            "title": "Origin TimedTrajectory → Adapter writeServoj",
            "origin": {
                "label": "规划轨迹（origin）",
                "n_samples": int(traj.n_samples),
                "dt": float(traj.dt),
                "duration_s": float(traj.duration),
                "fields": ["t", "q", "qd", "qdd"],
                "frame": "model joints (rad)",
                "peak_qd_rad_s": round(peak_qd, 6),
                "peak_qd_deg_s": round(math.degrees(peak_qd), 3),
                "carries_velocity": True,
                "carries_acceleration": True,
                "note": "名义 qd/qdd 来自 v_max/a_max 时间参数化",
            },
            "adapted": {
                "label": "Adapter 作用后（CS66 servoj）",
                "n_samples": len(machine_qs),
                "dt": float(dt),
                "duration_s": float(duration),
                "fields": ["t", "joints_rad"],
                "frame": "machine joints (rad)",
                "peak_speed_from_delta_rad_s": round(max_speed, 6),
                "peak_speed_from_delta_deg_s": round(math.degrees(max_speed), 3),
                "carries_velocity": False,
                "carries_acceleration": False,
                "note": "只下发位置；qd/qdd 不进入 writeServoj",
            },
            "changes": [
                {
                    "key": "sample_count",
                    "from": int(traj.n_samples),
                    "to": len(machine_qs),
                    "text": f"采样 {traj.n_samples} → {len(machine_qs)}（servoj_time={dt}s 重采样）",
                },
                {
                    "key": "timebase",
                    "from": float(traj.dt),
                    "to": float(dt),
                    "text": f"时间基 dt {traj.dt}s → servoj_time {dt}s",
                },
                {
                    "key": "drop_qd_qdd",
                    "from": ["qd", "qdd"],
                    "to": [],
                    "text": "丢掉 qd/qdd：控制器只收 joints_rad，速度/加速度不再契约保证",
                },
                {
                    "key": "joint_map",
                    "from": "model q",
                    "to": "sign*q + offset",
                    "text": "模型关节 → 机台关节（offset/signs）",
                },
                {
                    "key": "command_shape",
                    "from": "TimedTrajectory.samples[]",
                    "to": "writeServoj stream",
                    "text": "整段轨迹对象 → 稠密 servoj_once 命令流 + preamble",
                },
            ],
            "aligned": aligned,
        }

        commands_out: Optional[list[dict[str, Any]]] = None
        truncated = False
        if include_commands:
            cap = max(8, int(max_commands))
            if len(stream) <= cap:
                commands_out = stream
            else:
                truncated = True
                head_n = max(4, cap // 2)
                tail_n = max(4, cap - head_n)
                commands_out = (
                    stream[:head_n]
                    + [
                        {
                            "op": "…",
                            "note": f"省略中间 {len(stream) - head_n - tail_n} 条",
                        }
                    ]
                    + stream[-tail_n:]
                )

        return {
            "ok": True,
            "adapter": self.describe(),
            "source": source,
            "summary": summary,
            "compare": compare,
            "map_example": map_example,
            "preamble": preamble,
            "commands": commands_out,
            "commands_truncated": truncated,
            "commands_total": len(stream),
            "warnings": warnings,
            "why": (
                "对比：左侧 origin=规划 TimedTrajectory(t,q,qd,qdd)；"
                "右侧 adapted=按 servoj_time 重采样 + 关节映射后的 writeServoj 流"
                "（位置 only，qd/qdd 不下发）"
            ),
        }

    def play(self, traj: TimedTrajectory, **opts: Any) -> dict[str, Any]:
        preview = self.translate(traj, include_commands=False, **opts)
        return {
            "ok": False,
            "live": False,
            "error": "live_not_enabled",
            "message": (
                "CS66 真机下发尚未启用；当前仅支持 translate 预览。"
                "启用后将按同款 servoj 流经 arm_cs_write 下发。"
            ),
            "preview_summary": preview.get("summary"),
            "warnings": preview.get("warnings") or [],
        }

    def stop(self, for_shutdown: bool = False) -> None:
        return


def default_cs66_adapter(**overrides: Any) -> Cs66ServojAdapter:
    return Cs66ServojAdapter(**overrides)
