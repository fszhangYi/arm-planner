"""Elite CS66 execution adapter: TimedTrajectory → writeTrajectoryPoint stream.

Uses the SDK trajectory channel (speed/acceleration overload) so nominal qd/qdd
can be carried as scalar speed/acc per waypoint — unlike writeServoj (position only).
"""

from __future__ import annotations

import math
from typing import Any, Optional, Sequence

from arm_planner.adapters.cs66_servoj import (
    _apply_machine_map,
    _finite6,
)
from arm_planner.types import TimedTrajectory


class Cs66TrajectoryAdapter:
    """CS66 ExternalControl + writeTrajectoryPoint (with speed/acceleration)."""

    id = "cs66_trajectory"
    label = "Elite CS66 · writeTrajectoryPoint"
    vendor = "elite_cs"

    def __init__(
        self,
        *,
        blend_radius: float = 0.05,
        waypoint_stride: int = 1,
        min_speed: float = 0.05,
        min_accel: float = 0.1,
        joint_offset_rad: Optional[Sequence[float]] = None,
        joint_signs: Optional[Sequence[float]] = None,
        robot_ip: str = "10.111.34.201",
        primary_port: int = 30001,
        require_rtsi: bool = True,
        timeout_ms: int = 5000,
    ) -> None:
        self.blend_radius = max(0.0, float(blend_radius))
        self.waypoint_stride = max(1, int(waypoint_stride))
        self.min_speed = max(1e-4, float(min_speed))
        self.min_accel = max(1e-4, float(min_accel))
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
        self.timeout_ms = int(timeout_ms)

    def describe(self) -> dict[str, Any]:
        return {
            "protocol": "Elite CS ExternalControl + writeTrajectoryPoint",
            "sdk": (
                "elite_cs_sdk.EliteDriver.writeTrajectoryPoint"
                "(positions, blend_radius, cartesian, speed, acceleration)"
            ),
            "units": "rad (joints); speed/acc scalars from peak |qd|/|qdd|",
            "ports": {
                "primary": self.primary_port,
                "rtsi": 30004,
                "trajectory": 50003,
                "reverse": [50001, 50003, 50004],
            },
            "blend_radius": self.blend_radius,
            "waypoint_stride": self.waypoint_stride,
            "joint_offset_rad": list(self.joint_offset_rad),
            "joint_signs": list(self.joint_signs),
            "robot_ip": self.robot_ip,
            "require_rtsi": self.require_rtsi,
            "live_ready": False,
            "notes": [
                "相对 writeServoj：可带 speed/acceleration，更接近规划 qd/qdd 语义",
                "SDK speed/acc 为标量（非每轴向量）；取该点 max|qd| / max|qdd|",
                "路点经 stride 抽稀；首尾必保留；blend 中间点用 blend_radius，端点 0",
                "预览不连真机",
            ],
        }

    def _pick_indices(self, n: int) -> list[int]:
        if n <= 0:
            return []
        if n == 1:
            return [0]
        stride = self.waypoint_stride
        idxs = list(range(0, n, stride))
        if idxs[-1] != n - 1:
            idxs.append(n - 1)
        # unique preserve order
        out: list[int] = []
        seen: set[int] = set()
        for i in idxs:
            if i not in seen:
                seen.add(i)
                out.append(i)
        return out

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
        idxs = self._pick_indices(len(samples))
        warnings: list[str] = []

        v_fallback = max(float(x) for x in (traj.v_max or [1.0]))
        a_fallback = max(float(x) for x in (traj.a_max or [2.0]))

        waypoints: list[dict[str, Any]] = []
        for k, i in enumerate(idxs):
            s = samples[i]
            q_m = _apply_machine_map(
                _finite6(s.q),
                offset=self.joint_offset_rad,
                signs=self.joint_signs,
            )
            qd = _finite6(s.qd)
            qdd = _finite6(s.qdd)
            speed = max((abs(x) for x in qd), default=0.0)
            accel = max((abs(x) for x in qdd), default=0.0)
            if speed < self.min_speed:
                speed = max(self.min_speed, v_fallback * 0.25)
            if accel < self.min_accel:
                accel = max(self.min_accel, a_fallback * 0.25)
            is_end = k == 0 or k == len(idxs) - 1
            blend = 0.0 if is_end else self.blend_radius
            waypoints.append(
                {
                    "i": k,
                    "sample_index": int(i),
                    "t": round(float(s.t), 6),
                    "positions": [round(x, 6) for x in q_m],
                    "positions_deg": [round(math.degrees(x), 4) for x in q_m],
                    "speed": round(float(speed), 6),
                    "speed_deg_s": round(math.degrees(speed), 3),
                    "acceleration": round(float(accel), 6),
                    "acceleration_deg_s2": round(math.degrees(accel), 2),
                    "blend_radius": round(float(blend), 6),
                    "cartesian": False,
                    "origin_qd_deg_s": [round(math.degrees(x), 3) for x in qd],
                    "origin_qdd_deg_s2": [round(math.degrees(x), 2) for x in qdd],
                }
            )

        if seed_joints_rad is not None and waypoints:
            seed = _finite6(seed_joints_rad)
            seed_m = _apply_machine_map(
                seed, offset=self.joint_offset_rad, signs=self.joint_signs
            )
            d = math.sqrt(
                sum((waypoints[0]["positions"][j] - seed_m[j]) ** 2 for j in range(6))
            )
            if d > math.radians(35.0):
                warnings.append(
                    f"轨迹首点相对 seed 偏离 {math.degrees(d):.1f}° "
                    "（真机下发前应先靠拢）"
                )

        cv = traj.collision_verify or {}
        if cv and cv.get("ok") is False:
            warnings.append(
                "collision_verify 未通过：预览仍可查看翻译，真机 play 默认应拒绝"
            )

        n_wp = len(waypoints)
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
                "op": "writeTrajectoryControlAction",
                "action": "START",
                "point_number": n_wp,
                "timeout_ms": self.timeout_ms,
            },
        ]

        stream: list[dict[str, Any]] = []
        for wp in waypoints:
            stream.append(
                {
                    "i": wp["i"],
                    "t": wp["t"],
                    "op": "writeTrajectoryPoint",
                    "positions": wp["positions"],
                    "positions_deg": wp["positions_deg"],
                    "blend_radius": wp["blend_radius"],
                    "cartesian": False,
                    "speed": wp["speed"],
                    "acceleration": wp["acceleration"],
                    "speed_deg_s": wp["speed_deg_s"],
                    "acceleration_deg_s2": wp["acceleration_deg_s2"],
                    "note": (
                        "SDK overload: "
                        "writeTrajectoryPoint(pos, blend, cartesian=False, speed, acc)"
                    ),
                }
            )
        stream.append(
            {
                "i": len(stream),
                "t": round(float(traj.duration), 6),
                "op": "writeTrajectoryControlAction",
                "action": "NOOP",
                "point_number": 0,
                "timeout_ms": self.timeout_ms,
                "note": "等待 trajectory result callback / 完成",
            }
        )

        peak_qd = 0.0
        for s in samples:
            for v in s.qd[:6]:
                peak_qd = max(peak_qd, abs(float(v)))

        # Aligned compare rows (subset of waypoints)
        n_align = min(8, max(2, n_wp))
        align_pick = (
            [0]
            if n_align == 1
            else [
                int(round(k * (n_wp - 1) / (n_align - 1))) for k in range(n_align)
            ]
        )
        aligned: list[dict[str, Any]] = []
        for ai in align_pick:
            wp = waypoints[ai]
            aligned.append(
                {
                    "t": wp["t"],
                    "origin": {
                        "q_deg": [
                            round(math.degrees(x), 3)
                            for x in _finite6(samples[wp["sample_index"]].q)
                        ],
                        "qd_deg_s": wp["origin_qd_deg_s"],
                        "qdd_deg_s2": wp["origin_qdd_deg_s2"],
                        "has_qd": True,
                        "has_qdd": True,
                    },
                    "adapted": {
                        "q_deg": wp["positions_deg"],
                        "speed_deg_s": wp["speed_deg_s"],
                        "acceleration_deg_s2": wp["acceleration_deg_s2"],
                        "blend_radius": wp["blend_radius"],
                        "has_qd": True,
                        "has_qdd": True,
                        "op": "writeTrajectoryPoint",
                        "note": "speed/acc 为标量峰值，非每轴向量",
                    },
                }
            )

        s0 = samples[0]
        map_example = {
            "planner_q_rad": [round(float(x), 6) for x in s0.q[:6]],
            "planner_q_deg": [round(math.degrees(float(x)), 4) for x in s0.q[:6]],
            "machine_q_rad": waypoints[0]["positions"] if waypoints else [],
            "machine_q_deg": waypoints[0]["positions_deg"] if waypoints else [],
            "formula": "q_machine[i] = sign[i] * q_model[i] + offset[i]",
            "joint_offset_rad": list(self.joint_offset_rad),
            "joint_signs": list(self.joint_signs),
        }

        source = {
            "job_id": traj.job_id,
            "method": traj.method,
            "planner_dt": float(traj.dt),
            "planner_n_samples": int(traj.n_samples),
            "planner_duration": float(traj.duration),
            "path_waypoints": int(traj.path_waypoints),
            "densified_waypoints": int(traj.densified_waypoints),
            "collision_verify_ok": None if not cv else bool(cv.get("ok")),
            "peak_qd_rad_s": round(peak_qd, 6),
            "fields": ["t", "q", "qd", "qdd"],
        }

        summary = {
            "adapter_id": self.id,
            "target": "EliteDriver.writeTrajectoryPoint",
            "n_waypoints": n_wp,
            "n_stream_ops": len(stream),
            "duration_s": float(traj.duration),
            "waypoint_stride": self.waypoint_stride,
            "blend_radius": self.blend_radius,
            "resample_ratio": round(n_wp / max(1, traj.n_samples), 3),
            "fields": ["positions", "speed", "acceleration", "blend_radius"],
            "drops": [],
            "keeps": ["speed←max|qd|", "acceleration←max|qdd|"],
            # UI reuse
            "n_servoj": n_wp,
            "servoj_dt": None,
            "peak_joint_speed_rad_s": round(peak_qd, 6),
            "rate_limit_hits": 0,
        }

        compare = {
            "title": "Origin TimedTrajectory → Adapter writeTrajectoryPoint",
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
                "note": "每轴 qd/qdd 向量",
            },
            "adapted": {
                "label": "Adapter 作用后（CS66 trajectory）",
                "n_samples": n_wp,
                "dt": None,
                "duration_s": float(traj.duration),
                "fields": ["positions", "speed", "acceleration", "blend_radius"],
                "frame": "machine joints (rad)",
                "peak_speed_from_delta_rad_s": round(peak_qd, 6),
                "peak_speed_from_delta_deg_s": round(math.degrees(peak_qd), 3),
                "carries_velocity": True,
                "carries_acceleration": True,
                "note": "保留 speed/acc（标量）；非 servoj 纯位置流",
            },
            "changes": [
                {
                    "key": "sample_count",
                    "from": int(traj.n_samples),
                    "to": n_wp,
                    "text": f"采样 {traj.n_samples} → {n_wp} 路点（stride={self.waypoint_stride}）",
                },
                {
                    "key": "keep_speed_acc",
                    "from": ["qd", "qdd"],
                    "to": ["speed", "acceleration"],
                    "text": "qd/qdd → 标量 speed/acceleration（每点取峰值）写入 writeTrajectoryPoint",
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
                    "to": "writeTrajectoryControlAction + writeTrajectoryPoint[]",
                    "text": "整段轨迹 → 轨迹通道批量路点（非稠密 servoj）",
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
                "对比：origin=规划 TimedTrajectory(t,q,qd,qdd)；"
                "adapted=writeTrajectoryPoint 路点（positions+speed+acceleration），"
                "相对 writeServoj 可保留速度/加速度语义（标量）"
            ),
        }

    def play(self, traj: TimedTrajectory, **opts: Any) -> dict[str, Any]:
        preview = self.translate(traj, include_commands=False, **opts)
        return {
            "ok": False,
            "live": False,
            "error": "live_not_enabled",
            "message": (
                "CS66 writeTrajectoryPoint 真机下发尚未启用；当前仅支持 translate 预览。"
            ),
            "preview_summary": preview.get("summary"),
            "warnings": preview.get("warnings") or [],
        }

    def stop(self, for_shutdown: bool = False) -> None:
        return
