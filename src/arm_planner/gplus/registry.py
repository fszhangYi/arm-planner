"""G1–G12 registry: server_service run vs client_submit analyze."""

from __future__ import annotations

from typing import Any, Optional

from arm_planner.gplus import (
    g1_evidence,
    g2_safety_inject,
    g3_exec_gate,
    g4_catalog_bench,
    g5_calib_report,
    g6_plan_diagnose,
    g7_segment_templates,
    g8_r8_deepen,
    g9_trajopt_stub,
    g10_online_scene_stub,
    g11_dynamics_stub,
    g12_fsafety_stub,
)
from arm_planner.gplus.base import (
    MODE_CLIENT,
    MODE_DEFERRED,
    MODE_SERVER,
    GResult,
    meta_dict,
    needs_client_submit,
)

_MODULES = {
    "G1": g1_evidence,
    "G2": g2_safety_inject,
    "G3": g3_exec_gate,
    "G4": g4_catalog_bench,
    "G5": g5_calib_report,
    "G6": g6_plan_diagnose,
    "G7": g7_segment_templates,
    "G8": g8_r8_deepen,
    "G9": g9_trajopt_stub,
    "G10": g10_online_scene_stub,
    "G11": g11_dynamics_stub,
    "G12": g12_fsafety_stub,
}

MODULES = _MODULES

G17_IDS = ("G1", "G2", "G3", "G4", "G5", "G6", "G7")
G17_SERVER_IDS = ("G3", "G4", "G6", "G7")
G17_CLIENT_IDS = ("G1", "G2", "G5")


def get_module(module_id: str):
    key = str(module_id or "").strip().upper()
    if key not in _MODULES:
        raise KeyError(key)
    return _MODULES[key]


def list_modules() -> dict[str, Any]:
    items = []
    for mid, mod in _MODULES.items():
        m = meta_dict(mod.META)
        m["hw_playbook"] = mod.hw_playbook()
        if hasattr(mod, "materials_schema"):
            try:
                m["materials_schema"] = mod.materials_schema()
            except Exception:  # noqa: BLE001
                pass
        items.append(m)
    return {
        "ok": True,
        "branch": "G_plus",
        "architecture": "client_prepares_server_analyzes",
        "count": len(items),
        "modules": items,
        "server_service": [m["id"] for m in items if m["mode"] == MODE_SERVER],
        "client_submit": [m["id"] for m in items if m["mode"] == MODE_CLIENT],
        "deferred": [m["id"] for m in items if m["mode"] == MODE_DEFERRED],
        # legacy key for older clients
        "offline_ready": [m["id"] for m in items if m["mode"] == MODE_SERVER],
    }


def _enrich(mod, result: GResult) -> dict[str, Any]:
    out = result.to_dict()
    out["meta"] = meta_dict(mod.META)
    out["hw_playbook"] = mod.hw_playbook()
    if hasattr(mod, "materials_schema"):
        try:
            out["materials_schema"] = mod.materials_schema()
        except Exception:  # noqa: BLE001
            pass
    return out


def run_module(
    svc: Any, module_id: str, *, params: Optional[dict[str, Any]] = None
) -> dict[str, Any]:
    """Run a server_service module. client_submit modules return guidance error."""
    mod = get_module(module_id)
    if needs_client_submit(mod.META.mode):
        if hasattr(mod, "run"):
            result = mod.run(svc, params=params or {})
        else:
            result = GResult(
                ok=False,
                module_id=module_id,
                mode=MODE_CLIENT,
                title=mod.META.title,
                error=f"{module_id} 为 client_submit，请 POST .../analyze 交卷",
            )
        return _enrich(mod, result)

    runner = getattr(mod, "run", None) or getattr(mod, "run_offline", None)
    if runner is None:
        raise AttributeError(f"{module_id} has no run()")
    result = runner(svc, params=params or {})
    return _enrich(mod, result)


def analyze_module(
    svc: Any, module_id: str, *, materials: Optional[dict[str, Any]] = None
) -> dict[str, Any]:
    """Client-submit analysis entry."""
    mod = get_module(module_id)
    if not hasattr(mod, "analyze"):
        return _enrich(
            mod,
            GResult(
                ok=False,
                module_id=module_id,
                mode=mod.META.mode,
                title=mod.META.title,
                error=f"{module_id} 不支持 analyze（mode={mod.META.mode}）；请用 /run",
            ),
        )
    result = mod.analyze(svc, materials=materials or {})
    return _enrich(mod, result)


def run_module_offline(
    svc: Any, module_id: str, *, params: Optional[dict[str, Any]] = None
) -> dict[str, Any]:
    """Back-compat alias → run_module."""
    return run_module(svc, module_id, params=params)


def run_server_g17(
    svc: Any, *, params_by_id: Optional[dict[str, dict[str, Any]]] = None
) -> dict[str, Any]:
    """Run only server_service modules in G1–G7; mark client_submit as pending."""
    params_by_id = params_by_id or {}
    results = []
    for mid in G17_IDS:
        mod = get_module(mid)
        if needs_client_submit(mod.META.mode):
            pending = GResult(
                ok=False,
                module_id=mid,
                mode=MODE_CLIENT,
                title=mod.META.title,
                error="待 Client 交卷 analyze",
                report={
                    "pending_client_submit": True,
                    "ui_blurb": f"{mid} 需客户端备料提交，服务端不假跑。",
                },
                next_hw_steps=[f"Client POST /api/gplus/modules/{mid}/analyze"],
            )
            results.append(_enrich(mod, pending))
        else:
            results.append(
                run_module(svc, mid, params=params_by_id.get(mid) or {})
            )
    n_ok = sum(1 for r in results if r.get("ok"))
    n_pending = sum(
        1
        for r in results
        if (r.get("report") or {}).get("pending_client_submit")
    )
    return {
        "ok": n_ok == len(G17_SERVER_IDS) and n_pending == len(G17_CLIENT_IDS),
        "n": len(results),
        "n_ok": n_ok,
        "n_pending_client": n_pending,
        "scope": "G1-G7",
        "server_ids": list(G17_SERVER_IDS),
        "client_ids": list(G17_CLIENT_IDS),
        "results": results,
        "architecture": "client_prepares_server_analyzes",
    }


def run_g17_offline(
    svc: Any, *, params_by_id: Optional[dict[str, dict[str, Any]]] = None
) -> dict[str, Any]:
    """Back-compat name → server-only G17 batch."""
    return run_server_g17(svc, params_by_id=params_by_id)


def run_all_offline(
    svc: Any,
    *,
    only_offline_ready: bool = True,
    params_by_id: Optional[dict[str, dict[str, Any]]] = None,
) -> dict[str, Any]:
    """Batch run server_service modules (legacy flag name kept)."""
    params_by_id = params_by_id or {}
    results = []
    for mid, mod in _MODULES.items():
        if only_offline_ready and mod.META.mode != MODE_SERVER:
            continue
        if mod.META.mode == MODE_DEFERRED:
            continue
        if needs_client_submit(mod.META.mode):
            continue
        results.append(
            run_module(svc, mid, params=params_by_id.get(mid) or {})
        )
    return {
        "ok": all(r.get("ok") for r in results) if results else False,
        "n": len(results),
        "n_ok": sum(1 for r in results if r.get("ok")),
        "results": results,
        "architecture": "client_prepares_server_analyzes",
    }


def dashboard(svc: Any) -> dict[str, Any]:
    listing = list_modules()
    prefs = getattr(svc, "gplus_prefs", None) or {}
    last_analyze = getattr(svc, "gplus_last_analyze", None) or {}
    return {
        "ok": True,
        "listing": listing,
        "prefs": prefs,
        "last_analyze": {
            k: {"has_report": True, "run_id": (v or {}).get("run_id")}
            for k, v in last_analyze.items()
            if isinstance(v, dict)
        },
        "profile_id": getattr(svc, "current_profile_id", None),
        "has_last_plan": getattr(svc, "last_result", None) is not None,
        "has_last_traj": getattr(svc, "last_trajectory", None) is not None,
        "architecture": "client_prepares_server_analyzes",
        "ui": {
            "panel_id": "gplusPanel",
            "topbar": "G+",
            "client_recipe": "ec616_gplus_g1",
        },
    }
