"""G6 — 规划失败可诊断 + 参数冻结包。"""

from __future__ import annotations

import time
from typing import Any, Optional

from arm_planner.gplus.base import MODE_SERVER, GMeta, GResult

META = GMeta(
    id="G6",
    title="规划诊断与参数冻结",
    gap_ref="§3.1 / §3.2",
    roi="mid_high",
    mode=MODE_SERVER,
    owner="server",
    summary="汇总最近规划结果、警告、种子与 R5/R9 开关，导出可复现冻结包。",
    missing=["标准失败原因码枚举贯通所有算法", "一键换种子重试策略产品化"],
    ui_hint="G+ → G6；失败时中栏自动弹出诊断卡",
)


def run(svc: Any, *, params: Optional[dict[str, Any]] = None) -> GResult:
    params = params or {}
    warnings: list[str] = []
    last = getattr(svc, "last_result", None)
    summary: dict[str, Any] = {}
    if last is not None:
        summary = {
            "ok": bool(getattr(last, "ok", False)),
            "algorithm": getattr(last, "algorithm", None),
            "message": getattr(last, "message", None),
            "n_waypoints": len(getattr(last, "path", []) or []),
            "planning_time_s": getattr(last, "planning_time_s", None)
            or getattr(last, "elapsed_s", None),
            "warnings": list(getattr(last, "warnings", None) or []),
        }
    elif hasattr(svc, "last_plan_summary"):
        try:
            summary = svc.last_plan_summary() or {}
        except Exception as exc:  # noqa: BLE001
            warnings.append(str(exc))

    # Infer simple reason codes
    codes: list[str] = []
    ok = bool(summary.get("ok"))
    msg = str(summary.get("message") or "").lower()
    if not summary:
        codes.append("NO_LAST_PLAN")
    elif ok:
        codes.append("OK")
    else:
        if "collision" in msg or "碰" in msg:
            codes.append("COLLISION")
        if "timeout" in msg or "超时" in msg:
            codes.append("TIMEOUT")
        if "limit" in msg or "限位" in msg:
            codes.append("JOINT_LIMIT")
        if "ik" in msg:
            codes.append("IK_FAIL")
        if not codes:
            codes.append("PLAN_FAIL_OTHER")

    freeze = {
        "frozen_at": time.strftime("%Y-%m-%dT%H:%M:%S"),
        "profile_id": getattr(svc, "current_profile_id", None),
        "scene_id": getattr(svc, "current_scene_id", None),
        "params_hint": params.get("plan_params")
        or getattr(svc, "last_plan_params", None)
        or {"note": "前端提交当前表单 seed/algorithm/R5/R9"},
        "result_summary": summary,
        "reason_codes": codes,
        "ui_blurb": "诊断码 " + ",".join(codes) + "；冻结包可复现本次规划参数与结果。",
    }
    return GResult(
        ok=True,
        module_id="G6",
        mode=MODE_SERVER,
        title=META.title,
        report=freeze,
        artifacts=[{"kind": "param_freeze", "body": freeze}],
        next_hw_steps=[
            "失败时一键「换种子重试」并保留 freeze 链",
            "将 reason_codes 写入 HIL 报表",
        ],
        warnings=warnings,
    )


def hw_playbook() -> dict[str, Any]:
    return {
        "module_id": "G6",
        "steps": [
            {"ui": "规划失败 → G+ G6", "api": "run-offline"},
            {"ui": "下载冻结包 JSON", "note": "复现与工单附件"},
        ],
    }


def run_offline(svc: Any, *, params: Optional[dict[str, Any]] = None) -> GResult:
    return run(svc, params=params)
