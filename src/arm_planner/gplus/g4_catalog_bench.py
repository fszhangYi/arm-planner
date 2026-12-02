"""G4 — 场景 catalog 批量跑分（交互批跑：default pose × N，成功率/耗时/路径指标 + 失败分类）。"""

from __future__ import annotations

import math
import time
from typing import Any, Optional

from arm_planner.gplus.base import MODE_SERVER, GMeta, GResult
from arm_planner.gplus.teach import teach_book

META = GMeta(
    id="G4",
    title="Catalog 批量跑分",
    gap_ref="§3.2 / §3.3",
    roi="high",
    mode=MODE_SERVER,
    owner="server",
    summary=(
        "对构型 scenes/catalog 各场景 default pose 批跑规划，"
        "汇总成功率 / 耗时 / 路点·长度·折角，失败分类；门槛门禁（交互批跑，非 CI 接线）。"
    ),
    missing=["CI 门槛红线文件", "全 pose_pairs 夜间全量"],
    ui_hint="G+ → G4；Client 组合看跑分表与门槛 verdict",
)

FAIL_CLASSES = (
    "apply_failed",
    "collision",
    "timeout",
    "plan_error",
    "not_executable",
)


def _as_scene_id_list(raw: Any) -> list[str]:
    if raw is None or raw == "":
        return []
    if isinstance(raw, str):
        return [s.strip() for s in raw.replace(";", ",").split(",") if s.strip()]
    if isinstance(raw, (list, tuple)):
        out: list[str] = []
        for item in raw:
            s = str(item).strip()
            if s:
                out.append(s)
        return out
    return [str(raw).strip()] if str(raw).strip() else []


def _percentile(sorted_vals: list[float], p: float) -> Optional[float]:
    if not sorted_vals:
        return None
    if len(sorted_vals) == 1:
        return float(sorted_vals[0])
    rank = (len(sorted_vals) - 1) * (p / 100.0)
    lo = int(math.floor(rank))
    hi = int(math.ceil(rank))
    if lo == hi:
        return float(sorted_vals[lo])
    w = rank - lo
    return float(sorted_vals[lo] * (1.0 - w) + sorted_vals[hi] * w)


def _path_qs(result: Any) -> list[list[float]]:
    path = getattr(result, "path", None) or []
    qs: list[list[float]] = []
    for p in path:
        q = getattr(p, "q", None)
        if q is None and isinstance(p, dict):
            q = p.get("q")
        if q is not None:
            qs.append([float(x) for x in q])
    return qs


def _n_turns(qs: list[list[float]], min_angle_rad: float = 0.2) -> int:
    """Count joint-space corners where consecutive segment angle ≥ min_angle_rad."""
    if len(qs) < 3:
        return 0
    turns = 0
    for i in range(1, len(qs) - 1):
        a = [qs[i][j] - qs[i - 1][j] for j in range(len(qs[i]))]
        b = [qs[i + 1][j] - qs[i][j] for j in range(len(qs[i]))]
        na = math.sqrt(sum(x * x for x in a))
        nb = math.sqrt(sum(x * x for x in b))
        if na < 1e-9 or nb < 1e-9:
            continue
        dot = sum(a[j] * b[j] for j in range(len(a))) / (na * nb)
        dot = max(-1.0, min(1.0, dot))
        ang = math.acos(dot)
        if ang >= min_angle_rad:
            turns += 1
    return turns


def _classify_fail(
    *,
    apply_err: Optional[str] = None,
    plan_msg: Optional[str] = None,
    service_code: Optional[str] = None,
    service_msg: Optional[str] = None,
) -> str:
    if apply_err:
        return "apply_failed"
    blob = " ".join(
        str(x) for x in (service_code, service_msg, plan_msg) if x
    ).lower()
    code = (service_code or "").lower()
    if "collision" in code or "collision" in blob or "碰撞" in blob:
        return "collision"
    if "timeout" in code or "timeout" in blob or "超时" in blob:
        return "timeout"
    return "plan_error"


def _one_trial(
    svc: Any,
    *,
    scene_id: str,
    scene_label: Any,
    pose_pair_id: str,
    check_executable: bool,
    timeout_s: float,
) -> dict[str, Any]:
    row: dict[str, Any] = {
        "scene_id": scene_id,
        "label": scene_label,
        "pose_pair_id": pose_pair_id,
        "ok": False,
        "plan_time_s": None,
        "n_waypoints": None,
        "path_length": None,
        "n_turns": None,
        "fail_class": None,
        "message": None,
        "gate": None,
    }
    try:
        applied = svc.apply_catalog_scene(
            str(scene_id), persist=False, apply_default_pose=True
        )
    except Exception as exc:  # noqa: BLE001
        code = getattr(exc, "code", None)
        row["fail_class"] = "apply_failed"
        row["message"] = f"apply_catalog_scene: {exc}"
        if code:
            row["service_code"] = str(code)
        return row

    pose = (applied or {}).get("applied_pose_pair") if isinstance(applied, dict) else None
    if not isinstance(pose, dict) or not pose.get("start_q") or not pose.get("goal_q"):
        # Fallback: resolve explicitly
        try:
            pose = svc.get_catalog_pose_pair(str(scene_id), str(pose_pair_id))
        except Exception as exc:  # noqa: BLE001
            row["fail_class"] = "apply_failed"
            row["message"] = f"无 default pose：{exc}"
            return row

    start = list(pose.get("start_q") or [])
    goal = list(pose.get("goal_q") or [])
    if not start or not goal:
        row["fail_class"] = "apply_failed"
        row["message"] = "default pose 缺少 start_q/goal_q"
        return row

    seed = pose.get("seed")
    extra: dict[str, Any] = {}
    if "path_optimize" in pose:
        extra["path_optimize"] = bool(pose.get("path_optimize"))
    if pose.get("raw_path"):
        # raw_path presets often need R5 off
        extra["path_optimize"] = False

    params_override: dict[str, Any] = {
        "timeout_s": float(timeout_s),
    }
    if seed is not None:
        try:
            params_override["seed"] = int(seed)
        except (TypeError, ValueError):
            pass
    if extra:
        params_override["extra"] = extra

    t0 = time.perf_counter()
    try:
        result = svc.run_plan(start, goal, params_override, store=True)
    except Exception as exc:  # noqa: BLE001
        elapsed = time.perf_counter() - t0
        row["plan_time_s"] = round(elapsed, 4)
        code = getattr(exc, "code", None)
        msg = str(exc)
        row["fail_class"] = _classify_fail(
            service_code=str(code) if code else None,
            service_msg=msg,
        )
        row["message"] = msg
        if code:
            row["service_code"] = str(code)
        return row

    elapsed = time.perf_counter() - t0
    row["plan_time_s"] = round(elapsed, 4)

    success = bool(getattr(result, "success", False))
    metrics = getattr(result, "metrics", None)
    msg = ""
    if metrics is not None:
        msg = str(getattr(metrics, "message", "") or "")
        row["n_waypoints"] = int(getattr(metrics, "n_waypoints", 0) or 0)
        row["path_length"] = float(getattr(metrics, "path_length", 0.0) or 0.0)
        # Prefer planner wall time if present (ms)
        t_ms = getattr(metrics, "time_ms", None)
        if t_ms is not None and float(t_ms) > 0:
            row["planner_time_ms"] = float(t_ms)

    qs = _path_qs(result)
    if row["n_waypoints"] is None:
        row["n_waypoints"] = len(qs)
    if (row["path_length"] is None or row["path_length"] == 0.0) and len(qs) >= 2:
        plen = 0.0
        for i in range(1, len(qs)):
            plen += math.sqrt(
                sum((qs[i][j] - qs[i - 1][j]) ** 2 for j in range(len(qs[i])))
            )
        row["path_length"] = round(plen, 6)
    row["n_turns"] = _n_turns(qs)

    if not success or len(qs) < 2:
        row["fail_class"] = _classify_fail(plan_msg=msg or "规划未成功")
        row["message"] = msg or "规划未成功"
        return row

    if check_executable:
        try:
            from arm_planner.gplus import g3_exec_gate

            g3 = g3_exec_gate.run(
                svc,
                params={
                    "require_executable": True,
                    "include_tt": True,
                    "strict_jerk": False,
                },
            )
            gate = (g3.report or {}).get("gate") if g3 else None
            row["gate"] = gate
            if not g3.ok or gate == "REJECT":
                row["fail_class"] = "not_executable"
                row["message"] = g3.error or "G3 门禁 REJECT"
                row["ok"] = False
                return row
        except Exception as exc:  # noqa: BLE001
            row["fail_class"] = "not_executable"
            row["message"] = f"G3 检查异常：{exc}"
            return row

    row["ok"] = True
    row["message"] = msg or "ok"
    return row


def run(svc: Any, *, params: Optional[dict[str, Any]] = None) -> GResult:
    params = params or {}
    profile = params.get("profile_id") or getattr(svc, "current_profile_id", None) or "elite_ec616"
    n_repeats = int(params.get("n_repeats") or 1)
    n_repeats = max(1, min(10, n_repeats))
    check_executable = bool(params.get("check_executable", True))
    timeout_s = float(params.get("timeout_s") or 60.0)
    success_rate_min = float(params.get("success_rate_min", 0.9))
    p95_plan_time_s = float(params.get("p95_plan_time_s", 30.0))
    filter_ids = _as_scene_id_list(params.get("scene_ids"))
    warnings: list[str] = []

    try:
        from arm_planner.runtime.scenes_catalog import load_catalog
    except Exception as exc:  # noqa: BLE001
        return GResult(
            ok=False,
            module_id="G4",
            mode=MODE_SERVER,
            title=META.title,
            error=f"无法加载 catalog 模块：{exc}",
        )

    # Ensure profile is active when caller only passed profile_id in params.
    try:
        cur = getattr(svc, "current_profile_id", None)
        if profile and cur != profile and hasattr(svc, "load_profile"):
            svc.load_profile(str(profile))
    except Exception as exc:  # noqa: BLE001
        warnings.append(f"load_profile({profile}) 跳过/失败：{exc}")

    cat = load_catalog(str(profile))
    scenes = [sc for sc in (cat.get("scenes") or []) if isinstance(sc, dict)]
    if filter_ids:
        want = set(filter_ids)
        scenes = [sc for sc in scenes if sc.get("id") in want]
        missing = sorted(want - {sc.get("id") for sc in scenes})
        if missing:
            warnings.append(f"未知 scene_ids 已忽略：{', '.join(missing)}")

    if not scenes:
        return GResult(
            ok=False,
            module_id="G4",
            mode=MODE_SERVER,
            title=META.title,
            report={
                "profile_id": profile,
                "n_scenes": 0,
                "scene_ids_filter": filter_ids or None,
                "ui_blurb": f"构型 {profile} 无可用场景可跑分",
            },
            error=f"构型 {profile} 无 scenes/catalog（或过滤后为空）",
        )

    trials: list[dict[str, Any]] = []
    for sc in scenes:
        sid = str(sc.get("id") or "")
        label = sc.get("label")
        ppid = sc.get("default_pose_pair")
        if not ppid:
            warnings.append(f"{sid}: 无 default_pose_pair，跳过")
            trials.append(
                {
                    "scene_id": sid,
                    "label": label,
                    "pose_pair_id": None,
                    "ok": False,
                    "plan_time_s": None,
                    "n_waypoints": None,
                    "path_length": None,
                    "n_turns": None,
                    "fail_class": "apply_failed",
                    "message": "无 default_pose_pair",
                    "gate": None,
                    "repeat": 0,
                }
            )
            continue
        for r in range(n_repeats):
            row = _one_trial(
                svc,
                scene_id=sid,
                scene_label=label,
                pose_pair_id=str(ppid),
                check_executable=check_executable,
                timeout_s=timeout_s,
            )
            row["repeat"] = r
            trials.append(row)

    n_total = len(trials)
    n_ok = sum(1 for t in trials if t.get("ok"))
    success_rate = (n_ok / n_total) if n_total else 0.0
    times = sorted(
        float(t["plan_time_s"])
        for t in trials
        if t.get("plan_time_s") is not None
    )
    p95 = _percentile(times, 95.0)

    fail_counts: dict[str, int] = {k: 0 for k in FAIL_CLASSES}
    for t in trials:
        fc = t.get("fail_class")
        if fc and fc in fail_counts:
            fail_counts[fc] += 1
        elif fc:
            fail_counts[str(fc)] = fail_counts.get(str(fc), 0) + 1

    gate_success = success_rate >= success_rate_min
    gate_p95 = True if p95 is None else (p95 <= p95_plan_time_s)
    overall_ok = n_total > 0 and gate_success and gate_p95

    thresholds = {
        "success_rate_min": success_rate_min,
        "p95_plan_time_s": p95_plan_time_s,
        "gate_success_rate": gate_success,
        "gate_p95": gate_p95,
    }
    summary = {
        "n_scenes": len(scenes),
        "n_repeats": n_repeats,
        "n_trials": n_total,
        "n_ok": n_ok,
        "success_rate": round(success_rate, 4),
        "p95_plan_time_s": round(p95, 4) if p95 is not None else None,
        "mean_plan_time_s": round(sum(times) / len(times), 4) if times else None,
        "check_executable": check_executable,
    }

    blurb = (
        f"跑分 {n_ok}/{n_total}（{success_rate * 100:.1f}%）"
        + (
            f" · p95={p95:.2f}s"
            if p95 is not None
            else ""
        )
        + (" · 门槛 PASS" if overall_ok else " · 门槛 FAIL")
    )

    report = {
        "profile_id": profile,
        "default_scene": cat.get("default_scene") or cat.get("default"),
        "scene_ids_filter": filter_ids or None,
        "summary": summary,
        "thresholds": thresholds,
        "fail_counts": fail_counts,
        "trials": trials,
        "gate": "PASS" if overall_ok else "FAIL",
        "ui_blurb": blurb,
        "suggested_thresholds": {
            "success_rate_min": 0.9,
            "p95_plan_time_s": 30,
            "note": "交互批跑默认；CI 红线另立",
        },
    }

    err = None
    if not overall_ok:
        reasons = []
        if not gate_success:
            reasons.append(
                f"成功率 {success_rate * 100:.1f}% < {success_rate_min * 100:.0f}%"
            )
        if not gate_p95 and p95 is not None:
            reasons.append(f"p95 {p95:.2f}s > {p95_plan_time_s}s")
        err = "门槛未通过：" + ("；".join(reasons) if reasons else "见报表")

    return GResult(
        ok=overall_ok,
        module_id="G4",
        mode=MODE_SERVER,
        title=META.title,
        report=report,
        artifacts=[
            {
                "kind": "catalog_bench",
                "n_trials": n_total,
                "n_ok": n_ok,
                "gate": report["gate"],
            }
        ],
        next_hw_steps=[
            "门槛 PASS 后再发布/联调",
            "失败行按 fail_class 分流（碰撞·超时·不可执行）",
        ],
        warnings=warnings,
        error=err,
    )


def run_offline(svc: Any, *, params: Optional[dict[str, Any]] = None) -> GResult:
    return run(svc, params=params)


def materials_schema() -> dict[str, Any]:
    return {
        "module_id": "G4",
        "mode": "server_service",
        "params": {
            "profile_id": {"type": "string", "default": "elite_ec616"},
            "scene_ids": {
                "type": "string|list",
                "desc": "逗号分隔或数组；空=全 catalog",
            },
            "n_repeats": {"type": "integer", "default": 1, "min": 1, "max": 10},
            "timeout_s": {"type": "number", "default": 60},
            "check_executable": {
                "type": "boolean",
                "default": True,
                "desc": "成功规划后跑 G3 软门禁；REJECT→not_executable",
            },
            "success_rate_min": {"type": "number", "default": 0.9},
            "p95_plan_time_s": {"type": "number", "default": 30},
        },
        "semantics": "批量跑分 + 门槛；组合里收紧 success_rate_min 演示 FAIL 为失败即通过",
    }


def hw_playbook() -> dict[str, Any]:
    steps = [
        {"ui": "载入构型", "api": "POST /api/runtime/load-profile"},
        {
            "ui": "G4 跑分（应 PASS）",
            "api": "POST /api/gplus/modules/G4/run",
            "note": "scene_ids 可缩小；n_repeats=1",
        },
        {
            "ui": "门槛收紧（应 FAIL）",
            "api": "POST /api/gplus/modules/G4/run",
            "note": "success_rate_min=1.01；FAIL 即本步通过",
        },
    ]
    return teach_book(
        module_id="G4",
        client_recipe="ec616_gplus_g4",
        steps=steps,
        teach_steps=[
            {
                "title": "载入演示构型",
                "body": "顶栏选 elite_ec616；跑分前确认 profile 已加载。",
                "api": "POST /api/runtime/load-profile",
                "expect": "current_profile_id=elite_ec616",
                "ui": "顶栏构型下拉",
            },
            {
                "title": "G4 批量跑分应通过",
                "body": "G+ 运行 G4；可先缩小 scene_ids、n_repeats=1 加快演示。",
                "api": "POST /api/gplus/modules/G4/run",
                "expect": "success_rate 达默认门槛；报告含耗时/路径指标",
                "ui": "G+ 卡 G4 → 运行",
            },
            {
                "title": "收紧门槛演示 FAIL",
                "body": "再次跑 G4，params.success_rate_min=1.01；批跑 FAIL 即验证门槛生效。",
                "api": "POST /api/gplus/modules/G4/run",
                "expect": "ok=false 或 bench FAIL；本步演示通过",
                "ui": "G+ 摘要看失败分类",
            },
        ],
        materials_schema=materials_schema(),
    )
