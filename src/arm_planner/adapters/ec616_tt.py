"""Elite EC616 execution adapter: TimedTrajectory → elite.EC TT_add_joint dialect.

Preview/translation only. Live hardware belongs in arm-client (elirobots → elite.EC).
Do **not** reuse CS writeServoj / RTSI ports here.
"""

from __future__ import annotations

import math
from typing import Any, Optional, Sequence

from arm_planner.adapters.cs66_servoj import (
    _apply_machine_map,
    _finite6,
    _lerp_sample,
)
from arm_planner.types import TimedTrajectory


class Ec616TtAdapter:
    """EC616 TT joint stream adapter (EC series SDK dialect)."""

    id = "ec616_tt"
    label = "Elite EC616 · TT_add_joint"
    vendor = "elite_ec"

    def __init__(
        self,
        *,
        tt_t: float = 0.008,
        max_delta_deg: float = 2.0,
        stream_max_rad_s: float = 0.5,
        joint_offset_rad: Optional[Sequence[float]] = None,
        joint_signs: Optional[Sequence[float]] = None,
        robot_ip: str = "10.111.34.200",
        robot_tcp_port: int = 54321,
        monitor_port: int = 8056,
        response_enable: int = 0,
        notes: Optional[str] = None,
    ) -> None:
        self.tt_t = max(0.004, float(tt_t))
        self.max_delta_deg = max(0.05, float(max_delta_deg))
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
        self.robot_tcp_port = int(robot_tcp_port)
        self.monitor_port = int(monitor_port)
        self.response_enable = int(response_enable)
        self.notes = notes

    def describe(self) -> dict[str, Any]:
        return {
            "protocol": "Elite EC monitor + TT_init / TT_add_joint",
            "sdk": "elirobots → elite.EC",
            "sensors_driver": "sensors.drivers.arm.elite_write (arm_write)",
            "units": "TT_add_joint uses deg; planner stores rad",
            "ports": {
                "robot_tcp": self.robot_tcp_port,
                "monitor": self.monitor_port,
            },
            "robot_ip": self.robot_ip,
            "robot_tcp_port": self.robot_tcp_port,
            "monitor_port": self.monitor_port,
            "tt_t": self.tt_t,
            "max_delta_deg": self.max_delta_deg,
            "stream_max_rad_s": self.stream_max_rad_s,
            "response_enable": self.response_enable,
            "joint_offset_rad": list(self.joint_offset_rad),
            "joint_signs": list(self.joint_signs),
            "live_ready": False,
            "notes": [
                "EC616 is EC-series — not CS writeServoj / RTSI 30004",
                "Resample TimedTrajectory onto tt_t grid; client sends deg",
                "Server never connects; arm-client runs elite.EC pull loop",
                self.notes or "",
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
        dt = self.tt_t
        n_steps = max(1, int(math.ceil(duration / dt)) + 1)
        max_delta_rad = math.radians(self.max_delta_deg)

        machine_qs: list[list[float]] = []
        times: list[float] = []
        warnings: list[str] = []
        rate_hits = 0
        delta_hits = 0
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
                deltas = [abs(q_m[j] - prev_m[j]) for j in range(6)]
                speeds = [d / step_dt for d in deltas]
                peak = max(speeds) if speeds else 0.0
                max_speed = max(max_speed, peak)
                if peak > self.stream_max_rad_s + 1e-9:
                    rate_hits += 1
                if max(deltas) > max_delta_rad + 1e-9:
                    delta_hits += 1
            machine_qs.append(q_m)
            times.append(t)
            prev_m = q_m

        if rate_hits:
            warnings.append(
                f"{rate_hits} 个相邻 TT 步 |Δq|/dt 超过 stream_max_rad_s="
                f"{self.stream_max_rad_s:.3f}"
            )
        if delta_hits:
            warnings.append(
                f"{delta_hits} 个相邻 TT 步 |Δq| 超过 max_delta_deg="
                f"{self.max_delta_deg:.2f}（客户端应拒绝盲跳）"
            )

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
                "collision_verify 未通过：预览仍可查看翻译，真机执行默认应拒绝"
            )

        preamble = [
            {
                "op": "connect_ec",
                "robot_ip": self.robot_ip,
                "robot_tcp_port": self.robot_tcp_port,
                "monitor_port": self.monitor_port,
                "sdk": "elirobots.elite.EC",
            },
            {
                "op": "arm",
                "note": "robot_servo_on + set_servo_status(1)；open 不得自动使能",
            },
            {
                "op": "tt_init",
                "tt_t": self.tt_t,
                "response_enable": self.response_enable,
            },
        ]

        stream: list[dict[str, Any]] = []
        for i, (t, q_m) in enumerate(zip(times, machine_qs)):
            prev = machine_qs[i - 1] if i else list(q_m)
            stream.append(
                {
                    "i": i,
                    "t": round(float(t), 6),
                    "op": "tt_add_joint",
                    "joints_rad": [round(x, 6) for x in q_m],
                    "joints_deg": [round(math.degrees(x), 4) for x in q_m],
                    "reference_joints_rad": [round(x, 6) for x in prev],
                    "max_delta_deg": self.max_delta_deg,
                    "tt_t": self.tt_t,
                }
            )
        stream.append(
            {
                "i": len(stream),
                "t": round(duration, 6),
                "op": "stop",
                "note": "elite.EC.stop() / disarm",
            }
        )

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

        peak_qd = 0.0
        for s in samples:
            for v in s.qd[:6]:
                peak_qd = max(peak_qd, abs(float(v)))

        n_show = max(8, int(max_commands))
        if include_commands and len(stream) > n_show:
            head_n = max(4, n_show // 2)
            tail_n = n_show - head_n
            commands_out = preamble + stream[:head_n] + stream[-tail_n:]
            truncated = True
        else:
            commands_out = preamble + stream if include_commands else preamble
            truncated = False

        return {
            "ok": True,
            "adapter_id": self.id,
            "vendor": self.vendor,
            "target": "elite.EC.TT_add_joint",
            "tt_t": dt,
            "n_tt": len(machine_qs),
            "n_commands": len(preamble) + len(stream),
            "commands_truncated": truncated,
            "commands": commands_out if include_commands else preamble,
            "map_example": map_example,
            "warnings": [w for w in warnings if w],
            "summary": {
                "duration_s": round(duration, 4),
                "tt_t": dt,
                "n_points": len(machine_qs),
                "peak_stream_rad_s": round(max_speed, 4),
                "peak_qd_rad_s": round(peak_qd, 4),
                "seed_gap_rad": (
                    round(seed_gap_rad, 4) if seed_gap_rad is not None else None
                ),
                "max_delta_deg": self.max_delta_deg,
                "robot_ip": self.robot_ip,
                "robot_tcp_port": self.robot_tcp_port,
                "monitor_port": self.monitor_port,
            },
            "source": {
                "n_samples": len(samples),
                "collision_verify_ok": None
                if not cv
                else bool(cv.get("ok")),
            },
            "why": (
                "EC616 拉模式契约：客户端用 elirobots 执行 tt_add_joint(deg)，"
                "采 machinePos 交卷 analyze；本服务不连臂"
            ),
        }

    def play(self, traj: TimedTrajectory, **opts: Any) -> dict[str, Any]:
        raise RuntimeError(
            "ec616_tt 真机执行在 arm-client；服务端仅 translate/export"
        )

    def stop(self, for_shutdown: bool = False) -> None:
        return None


def default_ec616_adapter(**overrides: Any) -> Ec616TtAdapter:
    return Ec616TtAdapter(**overrides)
