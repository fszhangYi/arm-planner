"""G7 — 接近 / 过程 / 撤离多段模板（关节空间）+ 可选分段规划与契约版本。"""

from __future__ import annotations

import time
from typing import Any, Optional

import numpy as np

from arm_planner.gplus.base import MODE_SERVER, GMeta, GResult
from arm_planner.gplus.teach import teach_book

CONTRACT_VERSION = "g7.segment.v1"

META = GMeta(
    id="G7",
    title="接近/撤离段模板",
    gap_ref="§3.5",
    roi="mid",
    mode=MODE_SERVER,
    owner="server",
    summary=(
        "关节空间生成 approach → process → retreat；"
        "可选对各段规划并合并路径，写入执行契约版本号。"
    ),
    missing=["笛卡尔直线接近", "与 MES 夹具号联动"],
    ui_hint="G+ → G7；Client 配方 ec616_gplus_g7",
)


def _as_q(x: Any) -> Optional[np.ndarray]:
    if x is None:
        return None
    try:
        a = np.asarray(x, dtype=float).reshape(-1)
        return a if a.size >= 6 else None
    except Exception:  # noqa: BLE001
        return None


def _clip_q(svc: Any, q: np.ndarray) -> np.ndarray:
    robot = getattr(svc, "robot", None)
    if robot is not None and hasattr(robot, "clip_q"):
        return np.asarray(robot.clip_q(q), dtype=float).reshape(-1)
    return q


def _build_waypoints(
    svc: Any, start: np.ndarray, goal: np.ndarray, alpha: float
) -> dict[str, np.ndarray]:
    """Industrial-ish joint template: approach before start, retreat after goal."""
    d = goal - start
    approach = _clip_q(svc, start - alpha * d)
    retreat = _clip_q(svc, goal + alpha * d)
    return {
        "approach": approach,
        "process_start": start.copy(),
        "process_goal": goal.copy(),
        "retreat": retreat,
    }


def _plan_leg(
    svc: Any,
    *,
    name: str,
    qa: np.ndarray,
    qb: np.ndarray,
    plan_override: dict[str, Any],
) -> dict[str, Any]:
    row: dict[str, Any] = {
        "id": name,
        "start_q": qa.tolist(),
        "goal_q": qb.tolist(),
        "ok": False,
        "n_waypoints": 0,
        "seed_used": None,
        "message": None,
        "path_q": None,
    }
    try:
        result = svc.run_plan(
            qa.tolist(), qb.tolist(), dict(plan_override), store=False
        )
    except Exception as exc:  # noqa: BLE001
        row["message"] = str(exc)
        row["fail_class"] = "plan_error"
        return row
    ok = bool(getattr(result, "success", False))
    path = list(getattr(result, "path", None) or [])
    qs = []
    for p in path:
        if hasattr(p, "q"):
            qs.append([float(x) for x in p.q])
        else:
            qs.append([float(x) for x in np.asarray(p, dtype=float).reshape(-1)])
    row["ok"] = ok and len(qs) >= 2
    row["n_waypoints"] = len(qs)
    row["seed_used"] = getattr(result, "seed_used", None)
    metrics = getattr(result, "metrics", None)
    row["message"] = (
        getattr(metrics, "message", None) if metrics is not None else None
    ) or (None if row["ok"] else "段规划失败")
    row["path_q"] = qs if row["ok"] else None
    if not row["ok"]:
        row["fail_class"] = "plan_fail"
    return row


def _merge_paths(legs: list[dict[str, Any]]) -> list[list[float]]:
    merged: list[list[float]] = []
    for leg in legs:
        qs = leg.get("path_q") or []
        if not qs:
            continue
        if not merged:
            merged.extend(qs)
            continue
        # Drop duplicate junction waypoint
        if np.allclose(merged[-1], qs[0], atol=1e-9):
            merged.extend(qs[1:])
        else:
            merged.extend(qs)
    return merged


def _store_merged_path(
    svc: Any,
    *,
    merged: list[list[float]],
    start: np.ndarray,
    goal: np.ndarray,
    plan_override: dict[str, Any],
    seed_used: int,
) -> dict[str, Any]:
    """Publish merged geometric path + timed trajectory as last_* for export."""
    from arm_planner.planners._result import make_result
    from arm_planner.types import PlanParams

    robot = getattr(svc, "robot", None)
    if robot is None:
        return {"stored": False, "error": "未加载机械臂模型"}
    if len(merged) < 2:
        return {"stored": False, "error": "合并路径过短"}

    params = PlanParams().merged(plan_override)
    path_arr = [np.asarray(q, dtype=float) for q in merged]
    result = make_result(
        algorithm=str(plan_override.get("algorithm") or "g7_merged"),
        params=params,
        robot=robot,
        start=start,
        goal=goal,
        seed=int(seed_used),
        t0=time.perf_counter(),
        success=True,
        message=f"G7 合并路径 {len(merged)} 路点",
        path=path_arr,
        n_nodes=len(merged),
        n_iterations=0,
        warnings=[f"contract_version={CONTRACT_VERSION}"],
    )
    if hasattr(svc, "_store_last_plan"):
        svc._store_last_plan(
            result,
            start=start,
            goal=goal,
            params=params,
            clear_trajectory=True,
        )
    else:
        with svc._lock:
            svc.last_result = result
            svc.last_trajectory = None

    traj_info: dict[str, Any] = {"stored_path": True}
    try:
        traj = svc.generate_trajectory(
            result=result,
            auto_verify=True,
            store=True,
            require_collision_ok=True,
        )
        traj_info["timed"] = True
        traj_info["duration_s"] = getattr(traj, "duration", None)
        traj_info["n_samples"] = getattr(traj, "n_samples", None)
    except Exception as exc:  # noqa: BLE001
        traj_info["timed"] = False
        traj_info["traj_error"] = str(exc)
    return traj_info


def run(svc: Any, *, params: Optional[dict[str, Any]] = None) -> GResult:
    params = params or {}
    warnings: list[str] = []

    start = _as_q(params.get("start_q") or params.get("start"))
    goal = _as_q(params.get("goal_q") or params.get("goal"))
    if start is None or goal is None:
        start = start or _as_q(getattr(svc, "r5_demo_start_q", None))
        goal = goal or _as_q(getattr(svc, "r5_demo_goal_q", None))
    # Fall back to last plan endpoints
    if (start is None or goal is None) and getattr(svc, "last_result", None) is not None:
        last = svc.last_result
        try:
            start = start or _as_q(getattr(last, "start").q)
            goal = goal or _as_q(getattr(last, "goal").q)
        except Exception:  # noqa: BLE001
            pass
    if start is None or goal is None:
        return GResult(
            ok=False,
            module_id="G7",
            mode=MODE_SERVER,
            title=META.title,
            error="需要 start_q / goal_q（或已有演示/最近规划起终点）",
            report={"gate": "INCOMPLETE", "contract_version": CONTRACT_VERSION},
            next_hw_steps=["填写起终点后重跑 G7"],
        )

    dof = int(getattr(getattr(svc, "robot", None), "dof", start.size) or start.size)
    start = start[:dof]
    goal = goal[:dof]

    alpha = float(params.get("approach_blend", 0.15))
    alpha = min(max(alpha, 0.02), 0.45)
    wps = _build_waypoints(svc, start, goal, alpha)

    plan_segments = bool(params.get("plan_segments", False))
    store_merged = bool(params.get("store_merged", plan_segments))

    plan_override: dict[str, Any] = {
        "algorithm": params.get("algorithm") or "bi_rrt",
        "seed": int(params.get("seed") if params.get("seed") is not None else 7),
        "timeout_s": float(
            params.get("timeout_s") if params.get("timeout_s") is not None else 60
        ),
        "max_iterations": int(
            params.get("max_iterations")
            if params.get("max_iterations") is not None
            else 8000
        ),
        "extra": {
            "path_optimize": bool(params.get("path_optimize", True)),
            "traj_optimize": bool(params.get("traj_optimize", False)),
            "collision_replan_attempts": int(
                params.get("collision_replan_attempts") or 3
            ),
        },
    }

    legs_spec = [
        ("approach_leg", wps["approach"], wps["process_start"]),
        ("process_leg", wps["process_start"], wps["process_goal"]),
        ("retreat_leg", wps["process_goal"], wps["retreat"]),
    ]

    legs: list[dict[str, Any]] = []
    if plan_segments:
        for name, qa, qb in legs_spec:
            # Skip near-zero legs (identical endpoints after clip)
            if np.allclose(qa, qb, atol=1e-6):
                legs.append(
                    {
                        "id": name,
                        "start_q": qa.tolist(),
                        "goal_q": qb.tolist(),
                        "ok": True,
                        "n_waypoints": 2,
                        "seed_used": plan_override["seed"],
                        "message": "端点重合，跳过规划",
                        "path_q": [qa.tolist(), qb.tolist()],
                        "skipped": True,
                    }
                )
                continue
            legs.append(
                _plan_leg(
                    svc,
                    name=name,
                    qa=qa,
                    qb=qb,
                    plan_override=plan_override,
                )
            )
    else:
        for name, qa, qb in legs_spec:
            legs.append(
                {
                    "id": name,
                    "start_q": qa.tolist(),
                    "goal_q": qb.tolist(),
                    "ok": True,
                    "n_waypoints": None,
                    "message": "未规划（仅模板）",
                    "path_q": None,
                    "template_only": True,
                }
            )

    n_ok = sum(1 for L in legs if L.get("ok"))
    all_ok = n_ok == len(legs) and len(legs) > 0
    merged: list[list[float]] = []
    store_info: Optional[dict[str, Any]] = None
    if plan_segments and all_ok:
        merged = _merge_paths(legs)
        if store_merged and merged:
            seed_used = int(
                next(
                    (L.get("seed_used") for L in legs if L.get("seed_used") is not None),
                    plan_override["seed"],
                )
            )
            store_info = _store_merged_path(
                svc,
                merged=merged,
                start=wps["approach"],
                goal=wps["retreat"],
                plan_override=plan_override,
                seed_used=seed_used,
            )
            if store_info.get("traj_error"):
                warnings.append(f"赋时: {store_info['traj_error']}")

    gate = "PASS" if (not plan_segments or all_ok) else "FAIL"
    if not plan_segments:
        gate = "TEMPLATE"

    segments = {
        "version": CONTRACT_VERSION,
        "contract_version": CONTRACT_VERSION,
        "gate": gate,
        "approach_blend": alpha,
        "frozen_at": time.strftime("%Y-%m-%dT%H:%M:%S"),
        "profile_id": getattr(svc, "current_profile_id", None),
        "scene_id": getattr(svc, "current_scene_id", None),
        "approach": {"q": wps["approach"].tolist(), "role": "approach"},
        "process_start": {"q": wps["process_start"].tolist(), "role": "process_start"},
        "process_goal": {"q": wps["process_goal"].tolist(), "role": "process_goal"},
        "retreat": {"q": wps["retreat"].tolist(), "role": "retreat"},
        "sequence": ["approach", "process_start", "process_goal", "retreat"],
        "legs": [
            {
                **{k: v for k, v in L.items() if k != "path_q"},
                **(
                    {"n_path": len(L["path_q"])}
                    if isinstance(L.get("path_q"), list)
                    else {}
                ),
            }
            for L in legs
        ],
        "summary": {
            "plan_segments": plan_segments,
            "store_merged": store_merged,
            "n_legs": len(legs),
            "n_ok": n_ok,
            "n_merged_waypoints": len(merged) if merged else None,
            "store": store_info,
        },
        "merged_path_preview": merged[:8] if merged else None,
        "apply_to_form": {
            "start_q": wps["approach"].tolist(),
            "goal_q": wps["retreat"].tolist(),
            "note": "起点=接近点，终点=撤离点",
        },
        "ui_blurb": (
            f"gate={gate} · blend={alpha:.2f} · "
            + (
                f"分段 {n_ok}/{len(legs)} 通过"
                if plan_segments
                else "仅生成关节模板"
            )
            + f" · 契约 {CONTRACT_VERSION}"
        ),
        "note": "关节空间接近/撤离；接臂前仍建议对各段做碰撞与可执行检查",
    }

    # Stash for export / Planner apply button
    try:
        svc.last_g7_template = segments
        svc.last_contract_version = CONTRACT_VERSION
        store = getattr(svc, "gplus_last_analyze", None) or {}
        store["G7"] = segments
        svc.gplus_last_analyze = store
    except Exception:  # noqa: BLE001
        pass

    overall_ok = gate in ("PASS", "TEMPLATE")
    return GResult(
        ok=overall_ok,
        module_id="G7",
        mode=MODE_SERVER,
        title=META.title,
        report=segments,
        artifacts=[
            {
                "kind": "segment_template",
                "contract_version": CONTRACT_VERSION,
                "gate": gate,
                "n_legs_ok": n_ok,
            }
        ],
        next_hw_steps=[
            "plan_segments=true 生成可导出轨迹",
            "Client 配方 ec616_gplus_g7 验收",
            "真机先 dry_run 整段",
        ],
        warnings=warnings,
        error=None if overall_ok else "一段或多段规划失败",
    )


def hw_playbook() -> dict[str, Any]:
    steps = [
        {
            "ui": "填起终点 → G7 生成接近/过程/撤离",
            "api": "POST /api/gplus/modules/G7/run",
        },
        {
            "ui": "分段规划并合并",
            "note": "params.plan_segments=true, store_merged=true",
        },
        {"ui": "导出契约", "note": f"contract_version={CONTRACT_VERSION}"},
    ]
    return teach_book(
        module_id="G7",
        client_recipe="ec616_gplus_g7",
        steps=steps,
        teach_steps=[
            {
                "title": "中栏填起终点",
                "body": "接近/过程/撤离三段模板依赖当前 q_start/q_goal。",
                "api": "POST /api/gplus/modules/G7/run",
                "expect": "报告含三段关节路点",
                "ui": "G+ G7 → 运行；或「应用到表单」",
            },
            {
                "title": "分段规划并合并（可选）",
                "body": "plan_segments=true 时每段单独规划再合并为 last_trajectory。",
                "api": "POST /api/gplus/modules/G7/run",
                "expect": "store_merged 后三维可回放",
                "ui": "G+ 摘要 + 中栏起终点",
            },
            {
                "title": "契约版本核对",
                "body": f"导出/下游 Client 应识别 {CONTRACT_VERSION}。",
                "expect": "报告 contract_version 一致",
                "ui": "执行页导出",
            },
        ],
        contract_version=CONTRACT_VERSION,
    )


def run_offline(svc: Any, *, params: Optional[dict[str, Any]] = None) -> GResult:
    return run(svc, params=params)
