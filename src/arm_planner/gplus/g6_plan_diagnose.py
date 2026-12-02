"""G6 — 规划失败可诊断 + 参数冻结包 + 换种子重试。"""

from __future__ import annotations

import time
from typing import Any, Optional

from arm_planner.gplus.base import MODE_SERVER, GMeta, GResult
from arm_planner.gplus.teach import teach_book

REASON_CODES = (
    "OK",
    "NO_LAST_PLAN",
    "COLLISION",
    "TIMEOUT",
    "JOINT_LIMIT",
    "IK_FAIL",
    "NO_PATH",
    "PLAN_FAIL_OTHER",
)

META = GMeta(
    id="G6",
    title="规划诊断与参数冻结",
    gap_ref="§3.1 / §3.2",
    roi="mid_high",
    mode=MODE_SERVER,
    owner="server",
    summary=(
        "汇总最近规划结果与冻结参数（seed/算法/R5/R9）；"
        "失败可换种子重试并导出可复现冻结包。"
    ),
    missing=["标准失败原因码贯通所有算法内核", "冻结包写入 HIL 报表"],
    ui_hint="规划后 G+ → G6；Client 配方 ec616_gplus_g6 演示失败→诊断→换种子",
)


def _result_summary(last: Any) -> dict[str, Any]:
    if last is None:
        return {}
    metrics = getattr(last, "metrics", None)
    msg = None
    time_ms = None
    n_wp = None
    if metrics is not None:
        msg = getattr(metrics, "message", None)
        time_ms = getattr(metrics, "time_ms", None)
        n_wp = getattr(metrics, "n_waypoints", None)
    path = getattr(last, "path", None) or []
    if n_wp is None:
        n_wp = len(path)
    ok = bool(getattr(last, "success", getattr(last, "ok", False)))
    return {
        "ok": ok,
        "success": ok,
        "algorithm": getattr(last, "algorithm", None),
        "seed_used": getattr(last, "seed_used", None),
        "message": msg or getattr(last, "message", None),
        "n_waypoints": n_wp,
        "planning_time_ms": time_ms,
        "planning_time_s": (float(time_ms) / 1000.0) if time_ms is not None else None,
        "warnings": list(getattr(last, "warnings", None) or []),
        "job_id": getattr(last, "job_id", None),
    }


def _infer_reason_codes(summary: dict[str, Any]) -> list[str]:
    if not summary:
        return ["NO_LAST_PLAN"]
    if summary.get("ok"):
        return ["OK"]
    blob = " ".join(
        [
            str(summary.get("message") or ""),
            " ".join(str(w) for w in (summary.get("warnings") or [])),
        ]
    ).lower()
    codes: list[str] = []
    if any(k in blob for k in ("collision", "碰", "碰撞")):
        codes.append("COLLISION")
    if any(k in blob for k in ("timeout", "超时", "time out")):
        codes.append("TIMEOUT")
    if any(k in blob for k in ("limit", "限位", "joint limit")):
        codes.append("JOINT_LIMIT")
    if "ik" in blob:
        codes.append("IK_FAIL")
    if any(k in blob for k in ("无可行路径", "未找到路径", "no path", "no_path")):
        codes.append("NO_PATH")
    if not codes:
        codes.append("PLAN_FAIL_OTHER")
    # Deduplicate preserving order
    seen: set[str] = set()
    out: list[str] = []
    for c in codes:
        if c not in seen:
            seen.add(c)
            out.append(c)
    return out


def _plan_params_from_svc(
    svc: Any, *, override: Optional[dict[str, Any]] = None
) -> dict[str, Any]:
    base = dict(getattr(svc, "last_plan_params", None) or {})
    if override:
        for k, v in override.items():
            if v is not None:
                base[k] = v
    return base


def _build_freeze(
    svc: Any,
    *,
    summary: dict[str, Any],
    codes: list[str],
    plan_params: dict[str, Any],
    gate: str,
    retry_chain: Optional[list[dict[str, Any]]] = None,
) -> dict[str, Any]:
    return {
        "frozen_at": time.strftime("%Y-%m-%dT%H:%M:%S"),
        "gate": gate,
        "profile_id": plan_params.get("profile_id")
        or getattr(svc, "current_profile_id", None),
        "scene_id": plan_params.get("scene_id")
        or getattr(svc, "current_scene_id", None),
        "plan_params": plan_params,
        "result_summary": summary,
        "reason_codes": codes,
        "retry_chain": list(retry_chain or []),
        "ui_blurb": (
            f"gate={gate} · 诊断码 {','.join(codes)}；"
            "冻结包可复现 seed/算法/R5·R9 与结果。"
        ),
        "reason_code_enum": list(REASON_CODES),
    }


def _override_for_retry(
    frozen: dict[str, Any], params: dict[str, Any], new_seed: int
) -> dict[str, Any]:
    """Build plan params_override for reseed retry (relaxed defaults for demo)."""
    timeout_s = params.get("timeout_s")
    if timeout_s is None:
        timeout_s = frozen.get("timeout_s")
        # If last attempt was intentionally starved, bump to a workable default.
        if timeout_s is None or float(timeout_s) < 1.0:
            timeout_s = 60.0
    max_iterations = params.get("max_iterations")
    if max_iterations is None:
        max_iterations = frozen.get("max_iterations")
        if max_iterations is None or int(max_iterations) < 200:
            max_iterations = 8000
    extra = dict(frozen.get("extra") or {})
    if "path_optimize" in frozen and "path_optimize" not in extra:
        extra["path_optimize"] = bool(frozen.get("path_optimize"))
    if "traj_optimize" in frozen and "traj_optimize" not in extra:
        extra["traj_optimize"] = bool(frozen.get("traj_optimize"))
    if params.get("path_optimize") is not None:
        extra["path_optimize"] = bool(params.get("path_optimize"))
    if params.get("traj_optimize") is not None:
        extra["traj_optimize"] = bool(params.get("traj_optimize"))
    out: dict[str, Any] = {
        "algorithm": params.get("algorithm") or frozen.get("algorithm") or "bi_rrt",
        "seed": int(new_seed),
        "timeout_s": float(timeout_s),
        "max_iterations": int(max_iterations),
        "extra": extra,
    }
    return out


def run(svc: Any, *, params: Optional[dict[str, Any]] = None) -> GResult:
    params = params or {}
    warnings: list[str] = []
    last = getattr(svc, "last_result", None)
    summary = _result_summary(last)
    plan_params = _plan_params_from_svc(
        svc, override=params.get("plan_params") if isinstance(params.get("plan_params"), dict) else None
    )
    codes = _infer_reason_codes(summary)
    retry_chain: list[dict[str, Any]] = []
    reseed = bool(params.get("reseed_retry"))

    if not summary:
        freeze = _build_freeze(
            svc,
            summary={},
            codes=["NO_LAST_PLAN"],
            plan_params=plan_params,
            gate="NO_PLAN",
        )
        return GResult(
            ok=False,
            module_id="G6",
            mode=MODE_SERVER,
            title=META.title,
            error="无最近规划结果：请先 POST /api/plan/run",
            report={**freeze, "gate": "NO_PLAN"},
            artifacts=[{"kind": "param_freeze", "body": freeze}],
            next_hw_steps=["规划一次（可故意失败）→ 再跑 G6"],
            warnings=warnings,
        )

    gate = "DIAGNOSED"

    if reseed:
        start = plan_params.get("start")
        goal = plan_params.get("goal")
        if not (isinstance(start, list) and isinstance(goal, list) and start and goal):
            # Fall back to last_result joints
            try:
                start = list(getattr(last, "start").q)  # type: ignore[union-attr]
                goal = list(getattr(last, "goal").q)  # type: ignore[union-attr]
            except Exception:  # noqa: BLE001
                start, goal = None, None
        if not start or not goal:
            return GResult(
                ok=False,
                module_id="G6",
                mode=MODE_SERVER,
                title=META.title,
                error="换种子重试需要冻结的 start/goal",
                report={
                    "gate": "RETRY_FAIL",
                    "reason_codes": codes,
                    "plan_params": plan_params,
                },
                next_hw_steps=["重新规划以写入 last_plan_params"],
                warnings=warnings,
            )

        last_seed = int(
            plan_params.get("seed_used")
            or plan_params.get("seed")
            or getattr(last, "seed_used", 0)
            or 0
        )
        stride = int(params.get("seed_stride") or 10007)
        if params.get("new_seed") is not None:
            new_seed = int(params["new_seed"])
        else:
            new_seed = last_seed + stride

        override = _override_for_retry(plan_params, params, new_seed)
        retry_entry: dict[str, Any] = {
            "from_seed": last_seed,
            "to_seed": new_seed,
            "seed_stride": stride,
            "override": {
                k: override[k]
                for k in ("algorithm", "seed", "timeout_s", "max_iterations")
            },
        }
        try:
            result = svc.run_plan(
                list(start), list(goal), override, store=True
            )
        except Exception as exc:  # noqa: BLE001
            retry_entry["ok"] = False
            retry_entry["error"] = str(exc)
            retry_chain.append(retry_entry)
            freeze = _build_freeze(
                svc,
                summary=summary,
                codes=codes + ["PLAN_FAIL_OTHER"],
                plan_params=plan_params,
                gate="RETRY_FAIL",
                retry_chain=retry_chain,
            )
            return GResult(
                ok=False,
                module_id="G6",
                mode=MODE_SERVER,
                title=META.title,
                error=f"换种子重试异常: {exc}",
                report={**freeze, "gate": "RETRY_FAIL"},
                artifacts=[{"kind": "param_freeze", "body": freeze}],
                warnings=warnings,
            )

        summary = _result_summary(result)
        plan_params = _plan_params_from_svc(svc)
        codes = _infer_reason_codes(summary)
        retry_entry["ok"] = bool(summary.get("ok"))
        retry_entry["message"] = summary.get("message")
        retry_entry["n_waypoints"] = summary.get("n_waypoints")
        retry_chain.append(retry_entry)
        gate = "RETRY_PASS" if summary.get("ok") else "RETRY_FAIL"

    freeze = _build_freeze(
        svc,
        summary=summary,
        codes=codes,
        plan_params=plan_params,
        gate=gate,
        retry_chain=retry_chain,
    )
    overall_ok = True if not reseed else gate == "RETRY_PASS"

    return GResult(
        ok=overall_ok,
        module_id="G6",
        mode=MODE_SERVER,
        title=META.title,
        report={**freeze, "gate": gate},
        artifacts=[{"kind": "param_freeze", "body": freeze}],
        next_hw_steps=[
            "失败后设 reseed_retry=true 换种子重试",
            "下载冻结包 JSON 作工单附件",
        ],
        warnings=warnings,
        error=None
        if overall_ok
        else ("换种子重试未成功" if reseed else None),
    )


def hw_playbook() -> dict[str, Any]:
    steps = [
        {"ui": "规划（可故意失败）", "api": "POST /api/plan/run"},
        {"ui": "诊断冻结包", "api": "POST /api/gplus/modules/G6/run"},
        {
            "ui": "换种子重试",
            "api": "POST /api/gplus/modules/G6/run",
            "note": "params.reseed_retry=true；可选 new_seed / seed_stride",
        },
    ]
    return teach_book(
        module_id="G6",
        client_recipe="ec616_gplus_g6",
        steps=steps,
        teach_steps=[
            {
                "title": "触发一次规划",
                "body": "成功或失败均可；G6 读 last_result 做诊断。可故意收紧障碍制造失败。",
                "api": "POST /api/plan/run",
                "expect": "last_result 有记录",
                "ui": "中栏「规划」",
            },
            {
                "title": "G6 诊断与冻结包",
                "body": "G+ 点 G6；报告含 reason_code 与参数快照。",
                "api": "POST /api/gplus/modules/G6/run",
                "expect": "reason_codes 中之一；含 frozen_params",
                "ui": "G+ 卡 G6 → 运行",
            },
            {
                "title": "换种子重试（可选）",
                "body": "reseed_retry=true 演示自动换种子再规划。",
                "api": "POST /api/gplus/modules/G6/run",
                "expect": "新 seed 与重试结果写入报告",
                "ui": "G+ 报告 / Client 配方 ec616_gplus_g6",
            },
        ],
        reason_codes=list(REASON_CODES),
    )


def run_offline(svc: Any, *, params: Optional[dict[str, Any]] = None) -> GResult:
    return run(svc, params=params)
