"""G4 — 场景 catalog 批量跑分（离线：校验 catalog + 可选干跑首对）。"""

from __future__ import annotations

from typing import Any, Optional

from arm_planner.gplus.base import MODE_SERVER, GMeta, GResult

META = GMeta(
    id="G4",
    title="Catalog 批量跑分",
    gap_ref="§3.2 / §3.3",
    roi="high",
    mode=MODE_SERVER,
    owner="server",
    summary="读取构型 scenes/catalog，统计场景与 pose_pair；可选对 default 对做一次规划干跑。",
    missing=["CI 门槛红线", "N 次统计分布", "失败自动分类入库"],
    ui_hint="G+ → G4；左栏场景列表与跑分表联动",
)


def run(svc: Any, *, params: Optional[dict[str, Any]] = None) -> GResult:
    params = params or {}
    do_plan = bool(params.get("dry_plan_default", False))
    profile = params.get("profile_id") or getattr(svc, "current_profile_id", None) or "elite_ec616"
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

    cat = load_catalog(str(profile))
    scenes = cat.get("scenes") or []
    rows = []
    for sc in scenes:
        if not isinstance(sc, dict):
            continue
        pairs = sc.get("pose_pairs") or []
        rows.append(
            {
                "scene_id": sc.get("id"),
                "label": sc.get("label"),
                "n_pose_pairs": len(pairs),
                "default_pose_pair": sc.get("default_pose_pair"),
                "has_source": bool(sc.get("source") or sc.get("inline")),
            }
        )

    plan_trial = None
    if do_plan and rows:
        sid = cat.get("default_scene") or rows[0]["scene_id"]
        try:
            if hasattr(svc, "apply_catalog_scene"):
                applied = svc.apply_catalog_scene(
                    str(sid), persist=False, apply_default_pose=True
                )
            else:
                applied = {"ok": False, "error": "no apply_catalog_scene"}
            plan_trial = {"apply": applied}
            # Optional actual plan — may be slow; gate behind flag
            if params.get("run_plan") and hasattr(svc, "run_plan"):
                from arm_planner.types import PlanParams  # type: ignore

                # Best-effort: many codebases use dict params
                try:
                    result = svc.run_plan({})  # type: ignore[call-arg]
                    plan_trial["plan_ok"] = bool(
                        result.get("ok") if isinstance(result, dict) else getattr(result, "ok", False)
                    )
                except TypeError:
                    warnings.append("run_plan 签名不匹配，已跳过实跑")
                except Exception as exc:  # noqa: BLE001
                    plan_trial["plan_error"] = str(exc)
                    warnings.append(f"干跑规划失败：{exc}")
        except Exception as exc:  # noqa: BLE001
            warnings.append(f"apply scene 失败：{exc}")

    report = {
        "profile_id": profile,
        "n_scenes": len(rows),
        "scenes": rows,
        "default_scene": cat.get("default_scene") or cat.get("default"),
        "plan_trial": plan_trial,
        "ui_blurb": (
            f"构型 {profile} 下有 {len(rows)} 个命名场景可跑分；"
            "建议门槛 success≥90%、p95≤30s（尚未自动跑 N 次）。"
        ),
        "suggested_thresholds": {
            "success_rate_min": 0.9,
            "p95_plan_time_s": 30,
            "note": "门槛仅建议值，接入 CI 前可改",
        },
    }
    return GResult(
        ok=len(rows) > 0,
        module_id="G4",
        mode=MODE_SERVER,
        title=META.title,
        report=report,
        artifacts=[{"kind": "catalog_bench_skeleton", "n_scenes": len(rows)}],
        next_hw_steps=[
            "对每场景 default pose 跑 N=5，写 success/time/path_len",
            "门槛失败阻断发布",
        ],
        warnings=warnings,
        error=None if rows else f"构型 {profile} 无 scenes/catalog",
    )


def hw_playbook() -> dict[str, Any]:
    return {
        "module_id": "G4",
        "steps": [
            {"ui": "G+ G4 先校验 catalog", "api": "run-offline"},
            {"ui": "勾选 dry_plan_default / run_plan 做抽样", "note": "全量建议夜间 CI"},
        ],
    }


def run_offline(svc: Any, *, params: Optional[dict[str, Any]] = None) -> GResult:
    return run(svc, params=params)
