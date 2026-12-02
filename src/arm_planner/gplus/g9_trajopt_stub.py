"""G9 — TOPP-lite 重赋时插件（固定几何路径；非力矩/动力学）。

产品定位：旁路插件。不进 G1–G7 默认批跑；规划成功后可选调用，
用正反向扫描在 v/a 限幅下重算时间律，几何路点不变。

能力：
- 限幅 profile（lab / demo / aggressive）
- 峰值 qd/qdd 报表
- 基线轨迹快照 + restore
- compare_only（只对比不覆盖 last_trajectory）
- 可选 R3 可执行性检查
"""

from __future__ import annotations

from typing import Any, Optional

from arm_planner.gplus.base import MODE_SERVER, GMeta, GResult
from arm_planner.gplus.teach import teach_book

PLUGIN_ID = "g9.topp_lite.v1"

# Named limit bands (joint rad/s · rad/s²). Explicit v_max/a_max override these.
LIMIT_PROFILES: dict[str, dict[str, float]] = {
    "lab": {"v_max": 0.4, "a_max": 0.5},
    "demo": {"v_max": 0.8, "a_max": 1.2},
    "aggressive": {"v_max": 1.2, "a_max": 2.0},
}

META = GMeta(
    id="G9",
    title="TOPP 重赋时插件",
    gap_ref="§3.2",
    roi="mid_low",
    mode=MODE_SERVER,
    owner="server",
    summary=(
        "固定路径几何，用 TOPP-lite 正反向扫描重赋时；"
        "对比默认赋时时长，可 snapshot/restore 基线。非 R9 CHOMP，无力矩约束。"
    ),
    missing=["力矩/功率约束 TOPP", "与主路径默认赋时一键 A/B 切换 UI"],
    ui_hint="规划成功后 G+ → G9；或 Client 配方 ec616_gplus_g9；白盒 POST /api/plan/topp-retime",
)


def list_profiles() -> list[dict[str, Any]]:
    return [
        {"id": k, "v_max": v["v_max"], "a_max": v["a_max"]}
        for k, v in LIMIT_PROFILES.items()
    ]


def _path_from_svc(svc: Any) -> tuple[Optional[list[list[float]]], Optional[str]]:
    last = getattr(svc, "last_result", None)
    if last is None or not getattr(last, "path", None):
        return None, None
    if not bool(getattr(last, "success", False)):
        return None, None
    qs = []
    for wp in last.path:
        if hasattr(wp, "q"):
            qs.append([float(x) for x in wp.q])
        else:
            qs.append([float(x) for x in wp])
    if len(qs) < 2:
        return None, None
    return qs, str(getattr(last, "job_id", "") or "")


def _traj_summary(traj: Any, *, source: str) -> dict[str, Any]:
    if traj is None:
        return {"source": source, "duration_s": None}
    peaks = None
    try:
        samples = getattr(traj, "samples", None) or []
        if samples:
            import numpy as np

            dof = len(samples[0].qd) if samples[0].qd else 0
            peak_qd = np.zeros(dof, dtype=float)
            peak_qdd = np.zeros(dof, dtype=float)
            for s in samples:
                qd = np.asarray(s.qd, dtype=float).reshape(-1)
                qdd = np.asarray(s.qdd, dtype=float).reshape(-1)
                if qd.size >= dof and dof:
                    peak_qd = np.maximum(peak_qd, np.abs(qd[:dof]))
                if qdd.size >= dof and dof:
                    peak_qdd = np.maximum(peak_qdd, np.abs(qdd[:dof]))
            peaks = {
                "qd_rad_s": [round(float(x), 6) for x in peak_qd.tolist()],
                "qdd_rad_s2": [round(float(x), 6) for x in peak_qdd.tolist()],
                "qd_max_rad_s": round(float(np.max(peak_qd)) if peak_qd.size else 0.0, 6),
                "qdd_max_rad_s2": round(
                    float(np.max(peak_qdd)) if peak_qdd.size else 0.0, 6
                ),
            }
    except Exception:  # noqa: BLE001
        peaks = None
    return {
        "source": source,
        "method": getattr(traj, "method", None),
        "duration_s": float(getattr(traj, "duration", 0.0) or 0.0),
        "n_samples": int(getattr(traj, "n_samples", 0) or 0),
        "speed_scale": getattr(traj, "speed_scale", None),
        "peaks": peaks,
    }


def _baseline_duration(
    svc: Any, waypoints: list[list[float]], job_id: str
) -> dict[str, Any]:
    """Duration of current last_trajectory, or lab-default generate if missing."""
    traj = getattr(svc, "last_trajectory", None)
    if traj is not None and getattr(traj, "duration", None) is not None:
        return _traj_summary(traj, source="last_trajectory")
    try:
        base = svc.generate_trajectory(
            path=waypoints,
            result=getattr(svc, "last_result", None),
            auto_verify=False,
            store=True,
            require_collision_ok=False,
        )
        return _traj_summary(base, source="generated_default")
    except Exception as exc:  # noqa: BLE001
        return {"source": "unavailable", "duration_s": None, "error": str(exc)}


def _resolve_limits(params: dict[str, Any], svc: Any) -> tuple[Any, Any, str]:
    profile_raw = params.get("profile")
    profile = str(profile_raw).strip().lower() if profile_raw else "demo"
    if profile not in LIMIT_PROFILES:
        if profile_raw:
            raise ValueError(
                f"未知 profile={profile_raw!r}；可选 {sorted(LIMIT_PROFILES)}"
            )
        profile = "demo"
    band = LIMIT_PROFILES[profile]
    v_max = params.get("v_max")
    a_max = params.get("a_max")
    if v_max is None:
        v_max = band["v_max"]
        # If caller omitted profile+limits, still lift ultra-conservative lab
        # defaults that may live on traj_defaults when profile is demo.
        if profile == "demo":
            td = getattr(svc, "traj_defaults", None)
            td_v = getattr(td, "v_max", None) if td is not None else None
            if isinstance(td_v, (int, float)) and float(td_v) > float(v_max):
                v_max = float(td_v)
    if a_max is None:
        a_max = band["a_max"]
        if profile == "demo":
            td = getattr(svc, "traj_defaults", None)
            td_a = getattr(td, "a_max", None) if td is not None else None
            if isinstance(td_a, (int, float)) and float(td_a) > float(a_max):
                a_max = float(td_a)
    return v_max, a_max, profile


def _restore_baseline(svc: Any) -> GResult:
    snap = getattr(svc, "last_g9_baseline", None)
    if not isinstance(snap, dict) or snap.get("trajectory") is None:
        return GResult(
            ok=False,
            module_id="G9",
            mode=MODE_SERVER,
            title=META.title,
            error="无可恢复基线：请先成功跑一次 G9（会自动 snapshot）",
            report={
                "gate": "NO_BASELINE",
                "plugin": PLUGIN_ID,
                "action": "restore",
                "ui_blurb": "没有 last_g9_baseline 快照",
            },
        )
    traj = snap["trajectory"]
    verify = snap.get("verify")
    exe = snap.get("executability")
    with svc._lock:
        svc.last_trajectory = traj
        svc.last_trajectory_verify = dict(verify) if isinstance(verify, dict) else None
        if exe is not None:
            svc.last_executability = dict(exe) if isinstance(exe, dict) else exe
        else:
            svc.last_executability = getattr(traj, "executability", None)
    summary = _traj_summary(traj, source="restored_baseline")
    report = {
        "gate": "RESTORED",
        "plugin": PLUGIN_ID,
        "plugin_kind": "topp_retime",
        "action": "restore",
        "geometry_fixed": True,
        "baseline": snap.get("summary"),
        "restored": summary,
        "duration_after_s": summary.get("duration_s"),
        "stored": True,
        "ui_blurb": (
            f"gate=RESTORED · 已恢复基线 "
            f"T={summary.get('duration_s')}s · method={summary.get('method')}"
        ),
        "note": "几何不变；仅把 last_trajectory 换回 G9 前快照。",
    }
    try:
        svc.last_g9_topp = {
            "plugin": PLUGIN_ID,
            "action": "restore",
            "restored": summary,
            "baseline": snap.get("summary"),
        }
    except Exception:  # noqa: BLE001
        pass
    return GResult(
        ok=True,
        module_id="G9",
        mode=MODE_SERVER,
        title=META.title,
        report=report,
        artifacts=[{"kind": "topp_restore", "plugin": PLUGIN_ID}],
        next_hw_steps=["确认 last_trajectory.method 已回到基线赋时"],
        warnings=[],
    )


def run(svc: Any, *, params: Optional[dict[str, Any]] = None) -> GResult:
    params = params or {}
    warnings: list[str] = []

    action = str(params.get("action") or "run").strip().lower()
    if bool(params.get("restore_baseline")) or action in {"restore", "restore_baseline"}:
        return _restore_baseline(svc)

    waypoints = params.get("path")
    job_id = str(params.get("job_id") or "")
    if waypoints is not None:
        waypoints = [[float(x) for x in wp] for wp in waypoints]
        if len(waypoints) < 2:
            waypoints = None
    if not waypoints:
        waypoints, job_id_from_svc = _path_from_svc(svc)
        if not job_id:
            job_id = job_id_from_svc or ""
    if not waypoints:
        return GResult(
            ok=False,
            module_id="G9",
            mode=MODE_SERVER,
            title=META.title,
            error="需要成功的 last_result.path：请先规划",
            report={
                "gate": "NO_PATH",
                "plugin": PLUGIN_ID,
                "ui_blurb": "G9 是赋时插件，请先得到无碰路径",
                "profiles": list_profiles(),
            },
            next_hw_steps=["POST /api/plan/run 成功后再跑 G9"],
        )

    compare_only = bool(params.get("compare_only", False))
    store = bool(params.get("store", True)) and not compare_only
    verify = bool(params.get("verify_collision", True))
    check_executable = bool(params.get("check_executable", True))
    snapshot_baseline = bool(params.get("snapshot_baseline", True))

    try:
        v_max, a_max, profile = _resolve_limits(params, svc)
    except ValueError as exc:
        return GResult(
            ok=False,
            module_id="G9",
            mode=MODE_SERVER,
            title=META.title,
            error=str(exc),
            report={
                "gate": "FAIL",
                "plugin": PLUGIN_ID,
                "profiles": list_profiles(),
            },
        )

    dt = float(params.get("dt") if params.get("dt") is not None else 0.02)
    densify_step = float(
        params.get("densify_step")
        if params.get("densify_step") is not None
        else 0.08
    )

    # Snapshot current trajectory BEFORE generating default baseline / TOPP store.
    prev_traj = getattr(svc, "last_trajectory", None)
    prev_verify = getattr(svc, "last_trajectory_verify", None)
    prev_exec = getattr(svc, "last_executability", None)

    baseline = _baseline_duration(svc, waypoints, job_id or "")
    # After _baseline_duration, last_trajectory may already be the default timed traj.
    if snapshot_baseline:
        snap_traj = getattr(svc, "last_trajectory", None) or prev_traj
        try:
            svc.last_g9_baseline = {
                "trajectory": snap_traj,
                "verify": dict(getattr(svc, "last_trajectory_verify", None) or {})
                if getattr(svc, "last_trajectory_verify", None)
                else (
                    dict(prev_verify) if isinstance(prev_verify, dict) else prev_verify
                ),
                "executability": getattr(svc, "last_executability", None) or prev_exec,
                "summary": _traj_summary(snap_traj, source="baseline_snapshot"),
            }
        except Exception:  # noqa: BLE001
            pass

    method = str(params.get("method") or "topp_lite").strip().lower()
    if method not in ("topp_lite", "topp_torque"):
        return GResult(
            ok=False,
            module_id="G9",
            mode=MODE_SERVER,
            title=META.title,
            error=f"未知 method={method!r}；可选 topp_lite | topp_torque",
            report={
                "gate": "FAIL",
                "plugin": PLUGIN_ID,
                "method": method,
                "profiles": list_profiles(),
            },
        )
    dynamics_source = str(params.get("dynamics_source") or "identified").strip().lower()
    tau_max = params.get("tau_max")
    dynamics_override = params.get("dynamics")
    if isinstance(dynamics_override, dict) is False and dynamics_override is not None:
        dynamics_override = None

    try:
        if method == "topp_torque":
            from arm_planner.trajectory.topp_torque import topp_torque_retime_path

            traj, topp_rep = topp_torque_retime_path(
                waypoints,
                job_id=job_id or "",
                v_max=v_max,
                a_max=a_max,
                dt=dt,
                densify_step=densify_step,
                profile=profile,
                tau_max=tau_max if tau_max is not None else 50.0,
                dynamics_source=dynamics_source,
                dynamics=dynamics_override,
                svc=svc,
            )
        else:
            from arm_planner.trajectory.topp_lite import topp_retime_path

            traj, topp_rep = topp_retime_path(
                waypoints,
                job_id=job_id or "",
                v_max=v_max,
                a_max=a_max,
                dt=dt,
                densify_step=densify_step,
                profile=profile,
            )
    except Exception as exc:  # noqa: BLE001
        label = "TOPP-torque" if method == "topp_torque" else "TOPP-lite"
        return GResult(
            ok=False,
            module_id="G9",
            mode=MODE_SERVER,
            title=META.title,
            error=f"{label} 失败: {exc}",
            report={
                "gate": "FAIL",
                "plugin": PLUGIN_ID,
                "baseline": baseline,
                "profile": profile,
                "profiles": list_profiles(),
            },
        )

    verify_info: Optional[dict[str, Any]] = None
    exec_info: Optional[dict[str, Any]] = None

    if store:
        with svc._lock:
            svc.last_trajectory = traj
            svc.last_trajectory_verify = None
            svc.last_executability = None
        if verify and hasattr(svc, "verify_trajectory_collision"):
            try:
                verify_info = svc.verify_trajectory_collision(
                    source="timed",
                    check_segments=True,
                    stride=1,
                    max_samples=0,
                    store=True,
                    attach_to_traj=True,
                    triggered_by="g9_topp",
                )
                traj.collision_verify = dict(verify_info)
                if not verify_info.get("ok"):
                    warnings.append(
                        f"碰撞复核未通过：{verify_info.get('collision_count')} 处"
                    )
            except Exception as exc:  # noqa: BLE001
                warnings.append(f"碰撞复核异常: {exc}")
        if check_executable and hasattr(svc, "check_trajectory_executability"):
            try:
                exec_info = svc.check_trajectory_executability(
                    store=True,
                    triggered_by="g9_topp",
                    include_tt=False,
                    strict_jerk=False,
                    v_lim=v_max,
                    a_lim=a_max,
                )
                traj.executability = dict(exec_info)
                if not exec_info.get("ok", True):
                    codes = sorted(
                        {
                            str(f.get("code"))
                            for f in (exec_info.get("faults") or [])
                            if f.get("code")
                        }
                    )
                    warnings.append(
                        f"可执行性 L1 未通过：{','.join(codes) or 'faults'}"
                    )
            except Exception as exc:  # noqa: BLE001
                warnings.append(f"可执行性检查异常: {exc}")
    elif compare_only:
        warnings.append("compare_only：未写入 last_trajectory（可用 restore 无关）")

    dur_before = baseline.get("duration_s")
    dur_after = float(traj.duration)
    improved = None
    ratio = None
    if isinstance(dur_before, (int, float)) and dur_before > 1e-9:
        improved = dur_after <= float(dur_before) * 1.001
        ratio = dur_after / float(dur_before)

    gate = "PASS"
    if verify_info is not None and not verify_info.get("ok"):
        gate = "FAIL"
    elif exec_info is not None and not exec_info.get("ok", True):
        gate = "WARN"
        warnings.append("TOPP 通过但 R3 可执行性未过（gate=WARN）")
    elif improved is False:
        gate = "WARN"
        warnings.append("TOPP 时长未短于基线（限幅/加密不同属正常，请看对比）")

    topp_dict = topp_rep.to_dict()
    peaks = {
        "qd_rad_s": topp_dict.get("peak_qd_rad_s"),
        "qdd_rad_s2": topp_dict.get("peak_qdd_rad_s2"),
        "qd_max_rad_s": topp_dict.get("peak_qd_max_rad_s"),
        "qdd_max_rad_s2": topp_dict.get("peak_qdd_max_rad_s2"),
        "sdot": topp_dict.get("peak_sdot"),
    }
    if method == "topp_torque":
        peaks["peak_tau_nm"] = topp_dict.get("peak_tau_nm")
        peaks["peak_tau_max_nm"] = topp_dict.get("peak_tau_max_nm")
        peaks["tau_max"] = topp_dict.get("tau_max")
        peaks["torque_ok"] = topp_dict.get("torque_ok")
        peaks["scale_factor"] = topp_dict.get("scale_factor")
    if method == "topp_torque" and peaks.get("torque_ok") is False:
        gate = "WARN" if gate == "PASS" else gate
        warnings.append("力矩限幅未完全满足（已尽最大 time scale）")

    report = {
        "gate": gate,
        "plugin": PLUGIN_ID,
        "plugin_kind": "topp_retime",
        "action": "run",
        "geometry_fixed": True,
        "n_waypoints": len(waypoints),
        "profile": profile,
        "profiles": list_profiles(),
        "limits": {"v_max": v_max, "a_max": a_max, "dt": dt, "densify_step": densify_step},
        "method": method,
        "dynamics_source": dynamics_source if method == "topp_torque" else None,
        "tau_max": topp_dict.get("tau_max") if method == "topp_torque" else None,
        "torque_ok": topp_dict.get("torque_ok") if method == "topp_torque" else None,
        "peak_tau_nm": topp_dict.get("peak_tau_nm") if method == "topp_torque" else None,
        "peak_tau_max_nm": topp_dict.get("peak_tau_max_nm")
        if method == "topp_torque"
        else None,
        "scale_factor": topp_dict.get("scale_factor") if method == "topp_torque" else None,
        "baseline": baseline,
        "topp": topp_dict,
        "peaks": peaks,
        "duration_before_s": dur_before,
        "duration_after_s": dur_after,
        "duration_ratio": ratio,
        "shorter_or_equal": improved,
        "verify": {
            "ok": None if verify_info is None else bool(verify_info.get("ok")),
            "collision_count": None
            if verify_info is None
            else verify_info.get("collision_count"),
        },
        "executability": (
            {
                "ok": bool(exec_info.get("ok", True)),
                "n_faults": exec_info.get("n_faults"),
                "peaks": exec_info.get("peaks"),
            }
            if isinstance(exec_info, dict)
            else None
        ),
        "stored": store,
        "compare_only": compare_only,
        "baseline_snapshotted": bool(
            getattr(svc, "last_g9_baseline", None)
            and isinstance(getattr(svc, "last_g9_baseline", None), dict)
            and getattr(svc, "last_g9_baseline", {}).get("trajectory") is not None
        ),
        "ui_blurb": (
            f"gate={gate} · profile={profile} · {method} "
            + (
                f"{dur_before:.3f}s → {dur_after:.3f}s"
                if isinstance(dur_before, (int, float))
                else f"T={dur_after:.3f}s"
            )
            + f" · peak|qd|={peaks.get('qd_max_rad_s')}"
            + (
                f" · peak|τ|={peaks.get('peak_tau_max_nm')} Nm"
                if method == "topp_torque"
                else ""
            )
            + f" · {PLUGIN_ID}"
        ),
        "note": "几何不变；仅重赋时。勿与 R9 CHOMP（改路径）或赋时梯形默认混称。",
    }

    try:
        svc.last_g9_topp = {
            "plugin": PLUGIN_ID,
            "action": "run",
            "baseline": baseline,
            "topp": topp_dict,
            "peaks": peaks,
            "profile": profile,
            "method": method,
            "gate": gate,
            "duration_before_s": dur_before,
            "duration_after_s": dur_after,
            "peak_tau_max_nm": peaks.get("peak_tau_max_nm"),
            "torque_ok": peaks.get("torque_ok"),
            "stored": store,
            "compare_only": compare_only,
        }
        svc.last_contract_version = PLUGIN_ID
    except Exception:  # noqa: BLE001
        pass

    ok = gate in ("PASS", "WARN")
    return GResult(
        ok=ok,
        module_id="G9",
        mode=MODE_SERVER,
        title=META.title,
        report=report,
        artifacts=[
            {
                "kind": "topp_retime",
                "plugin": PLUGIN_ID,
                "duration_after_s": dur_after,
                "gate": gate,
                "profile": profile,
                "peaks": peaks,
            }
        ],
        next_hw_steps=[
            "对比 duration_before/after 与 peaks",
            "可 restore_baseline 回到快照",
            "可导出 last_trajectory（method=topp_lite 或 topp_torque）",
        ],
        warnings=warnings + list(topp_rep.warnings or []),
        error=None if ok else "TOPP 结果未通过（碰撞或失败）",
    )


def run_offline(svc: Any, *, params: Optional[dict[str, Any]] = None) -> GResult:
    return run(svc, params=params)


def hw_playbook() -> dict[str, Any]:
    steps = [
        {"ui": "先规划成功", "api": "POST /api/plan/run"},
        {
            "ui": "跑 G9 TOPP 插件",
            "api": "POST /api/gplus/modules/G9/run",
            "note": "params: profile|v_max/a_max/dt/store/compare_only/check_executable",
        },
        {
            "ui": "白盒重赋时",
            "api": "POST /api/plan/topp-retime",
            "note": "同插件能力；GET /api/plan/last/topp-retime",
        },
        {
            "ui": "恢复基线",
            "api": "POST /api/gplus/modules/G9/run",
            "note": "params.restore_baseline=true 或 action=restore",
        },
    ]
    return teach_book(
        module_id="G9",
        client_recipe="ec616_gplus_g9",
        steps=steps,
        teach_steps=[
            {
                "title": "规划成功后再 TOPP",
                "body": "G9 不改几何，只重算时间律；须先有 last_trajectory。",
                "api": "POST /api/plan/run",
                "expect": "ok=true",
                "ui": "中栏规划",
            },
            {
                "title": "G9 插件重赋时",
                "body": "选 lab/demo profile；可看峰值 qd/qdd 报表。",
                "api": "POST /api/gplus/modules/G9/run",
                "expect": "重赋后轨迹可回放；compare_only 不覆盖",
                "ui": "G+ G9 → 运行",
            },
            {
                "title": "白盒 API（可选）",
                "body": "POST /api/plan/topp-retime 与 G9 同能力。",
                "api": "POST /api/plan/topp-retime",
                "expect": "GET last/topp-retime 可读快照",
                "ui": "API / Client 配方",
            },
            {
                "title": "恢复基线",
                "body": "restore_baseline=true 撤销覆盖 last_trajectory。",
                "api": "POST /api/gplus/modules/G9/run",
                "expect": "轨迹回到快照",
                "ui": "G+ G9 报告",
            },
        ],
        plugin=PLUGIN_ID,
        profiles=list_profiles(),
        non_goals=["力矩约束", "改路径几何（那是 R5/R9）"],
    )
