"""G5 — 标定残差：Client 提交法兰/TCP 实测；服务端对比模型 flange 与 flange×TCP。"""

from __future__ import annotations

from typing import Any, Optional

from arm_planner.gplus.base import MODE_CLIENT, GMeta, GResult
from arm_planner.gplus.teach import teach_book

META = GMeta(
    id="G5",
    title="标定残差报告",
    gap_ref="§3.3 / §3.4",
    roi="mid_high",
    mode=MODE_CLIENT,
    owner="client",
    summary=(
        "Client 提交 q + measured_flange / measured_tcp + tcp；"
        "服务端对比模型法兰与法兰×TCP；无实测不做完整通过。"
    ),
    missing=["残差趋势回归入库", "CI 红线文件"],
    ui_hint="Client 备料 → POST G5/analyze；表单含 tcp / measured_flange / measured_tcp",
)


def materials_schema() -> dict[str, Any]:
    return {
        "module_id": "G5",
        "required": [
            "points[].q + (measured_flange 和/或 measured_tcp)；tcp 可选（默认用构型 tool）"
        ],
        "fields": {
            "tcp": {
                "type": "object",
                "desc": "法兰系 TCP：{enabled?, pose:{xyz,rpy}}；省略则用 robot.tool 或单位变换",
            },
            "points": {
                "type": "array",
                "desc": (
                    "[{id,q,measured_flange?,measured_tcp?}]；"
                    "pose 可为 {xyz,rpy?} 或 xyz 数组；"
                    "旧字段 measured_xyz 视为 measured_flange"
                ),
            },
            "q": {"type": "array", "desc": "单点关节（与 measured_* 联用）"},
            "measured_flange": {"type": "object|array", "desc": "单点实测法兰"},
            "measured_tcp": {"type": "object|array", "desc": "单点实测 TCP"},
            "measured_xyz": {
                "type": "array",
                "desc": "兼容旧字段 → measured_flange.xyz",
            },
            "compare_before": {"type": "array", "desc": "可选前次点集做前后对比"},
            "pos_err_m_max": {"type": "number", "default": 0.005},
            "rot_err_rad_max": {"type": "number", "default": 0.02},
            "include_snapshot": {"type": "boolean", "default": True},
            "label": {"type": "string"},
        },
        "semantics": (
            "服务端：model_flange=FK(q)；model_tcp=FK×tcp；"
            "分别对比 measured_flange / measured_tcp；"
            "两者都有时额外查 measured_flange×tcp ≈ measured_tcp"
        ),
    }


def _pose_from_legacy(point_or_mats: dict[str, Any], key: str) -> Any:
    if point_or_mats.get(key) is not None:
        return point_or_mats.get(key)
    return None


def _as_points(materials: dict[str, Any]) -> list[dict[str, Any]]:
    raw = materials.get("points")
    out: list[dict[str, Any]] = []
    if isinstance(raw, list) and raw:
        for i, p in enumerate(raw):
            if not isinstance(p, dict) or p.get("q") is None:
                continue
            mf = _pose_from_legacy(p, "measured_flange")
            mt = _pose_from_legacy(p, "measured_tcp")
            # Legacy: measured_xyz → flange
            if mf is None and p.get("measured_xyz") is not None:
                mf = {
                    "xyz": list(p["measured_xyz"]),
                    "rpy": list(p["measured_rpy"])
                    if p.get("measured_rpy") is not None
                    else None,
                }
            if mf is None and mt is None:
                continue
            out.append(
                {
                    "id": str(p.get("id") or f"p{i}"),
                    "label": p.get("label") or p.get("id") or f"p{i}",
                    "q": list(p["q"]),
                    "measured_flange": mf,
                    "measured_tcp": mt,
                }
            )
        return out

    q = materials.get("q")
    mf = materials.get("measured_flange")
    mt = materials.get("measured_tcp")
    if mf is None and materials.get("measured_xyz") is not None:
        mf = {
            "xyz": list(materials["measured_xyz"]),
            "rpy": list(materials["measured_rpy"])
            if materials.get("measured_rpy") is not None
            else None,
        }
    if q is not None and (mf is not None or mt is not None):
        return [
            {
                "id": "p0",
                "label": materials.get("label") or "p0",
                "q": list(q),
                "measured_flange": mf,
                "measured_tcp": mt,
            }
        ]
    return []


def _check_one(
    svc: Any,
    point: dict[str, Any],
    *,
    tcp: Optional[dict[str, Any]],
    tol_pos: float,
    tol_rot: float,
) -> dict[str, Any]:
    row: dict[str, Any] = {
        "id": point["id"],
        "label": point.get("label"),
        "ok": False,
        "message": None,
        "flange": None,
        "tcp_pose": None,
        "measured_consistency": None,
        "pos_err_mm": None,
    }
    robot = getattr(svc, "robot", None)
    if robot is None:
        row["message"] = "未加载机械臂模型"
        row["fail_class"] = "fk_error"
        return row
    try:
        from arm_planner.robot.calibration import fk_flange_tcp_check

        report = fk_flange_tcp_check(
            robot,
            list(point["q"]),
            tcp=tcp,
            measured_flange=point.get("measured_flange"),
            measured_tcp=point.get("measured_tcp"),
            tol_pos=tol_pos,
            tol_rot=tol_rot,
        )
    except Exception as exc:  # noqa: BLE001
        row["message"] = str(exc)
        row["fail_class"] = "fk_error"
        return row

    row["tcp"] = report.get("tcp")
    row["flange"] = report.get("flange")
    row["tcp_pose"] = report.get("tcp_pose")
    row["measured_consistency"] = report.get("measured_consistency")
    row["ok"] = bool(report.get("ok"))
    row["message"] = report.get("message")
    # Prefer flange err for summary; else tcp.
    fl = report.get("flange") or {}
    tip = report.get("tcp_pose") or {}
    if fl.get("checked") and fl.get("pos_err_mm") is not None:
        row["pos_err_mm"] = fl.get("pos_err_mm")
        row["pos_err_m"] = fl.get("pos_err_m")
        row["rot_err_deg"] = fl.get("rot_err_deg")
    elif tip.get("checked") and tip.get("pos_err_mm") is not None:
        row["pos_err_mm"] = tip.get("pos_err_mm")
        row["pos_err_m"] = tip.get("pos_err_m")
        row["rot_err_deg"] = tip.get("rot_err_deg")
    if not row["ok"]:
        row["fail_class"] = (
            "incomplete" if "需要 measured" in str(row["message"]) else "over_tol"
        )
    return row


def analyze(svc: Any, *, materials: Optional[dict[str, Any]] = None) -> GResult:
    materials = materials or {}
    points = _as_points(materials)
    warnings: list[str] = []

    if not points:
        return GResult(
            ok=False,
            module_id="G5",
            mode=MODE_CLIENT,
            title=META.title,
            error=(
                "完整 G5 需要 points[].q + measured_flange 和/或 measured_tcp"
                "（旧 measured_xyz 仍可读作法兰）"
            ),
            report={
                "incomplete": True,
                "materials_schema": materials_schema(),
                "ui_blurb": "待交卷：缺少法兰/TCP 实测",
                "gate": "INCOMPLETE",
            },
            next_hw_steps=["Client 备料：tcp + measured_flange / measured_tcp"],
        )

    tol_pos = float(materials.get("pos_err_m_max", 0.005))
    tol_rot = float(materials.get("rot_err_rad_max", 0.02))
    if "pos_err_m_max" not in materials:
        try:
            robot = getattr(svc, "robot", None)
            ft = getattr(robot, "fk_check_tolerance_m", None)
            if ft is not None:
                tol_pos = float(ft)
        except Exception:  # noqa: BLE001
            pass

    tcp = materials.get("tcp")
    snap = None
    if bool(materials.get("include_snapshot", True)):
        try:
            if hasattr(svc, "get_calibration"):
                snap = svc.get_calibration()
        except Exception as exc:  # noqa: BLE001
            warnings.append(f"snapshot: {exc}")

    rows = [
        _check_one(svc, p, tcp=tcp, tol_pos=tol_pos, tol_rot=tol_rot) for p in points
    ]
    n_ok = sum(1 for r in rows if r.get("ok"))
    errs = [float(r["pos_err_mm"]) for r in rows if r.get("pos_err_mm") is not None]
    overall_ok = len(rows) > 0 and n_ok == len(rows)

    compare_rows: list[dict[str, Any]] = []
    before_raw = materials.get("compare_before")
    before_pts = _as_points(
        {"points": before_raw, "tcp": tcp}
        if isinstance(before_raw, list)
        else (before_raw if isinstance(before_raw, dict) else {})
    )
    if before_pts:
        before_map = {
            b["id"]: _check_one(svc, b, tcp=tcp, tol_pos=tol_pos, tol_rot=tol_rot)
            for b in before_pts
        }
        for r in rows:
            b = before_map.get(r["id"])
            if not b:
                continue
            before_mm = b.get("pos_err_mm")
            after_mm = r.get("pos_err_mm")
            delta = None
            if before_mm is not None and after_mm is not None:
                delta = float(after_mm) - float(before_mm)
            compare_rows.append(
                {
                    "id": r["id"],
                    "before_pos_err_mm": before_mm,
                    "after_pos_err_mm": after_mm,
                    "delta_mm": delta,
                    "before_ok": b.get("ok"),
                    "after_ok": r.get("ok"),
                }
            )

    gate = "PASS" if overall_ok else "FAIL"
    label = materials.get("label") or materials.get("mode") or ""
    tcp_used = (rows[0].get("tcp") if rows else None) or tcp
    blurb = (
        f"残差 {n_ok}/{len(rows)} 过门槛"
        + (f" · max {max(errs):.2f} mm" if errs else "")
        + f" · {gate}"
        + (f" · {label}" if label else "")
    )

    report = {
        "label": label or None,
        "gate": gate,
        "tcp": tcp_used,
        "summary": {
            "n_points": len(rows),
            "n_ok": n_ok,
            "success_rate": (n_ok / len(rows)) if rows else 0.0,
            "max_pos_err_mm": max(errs) if errs else None,
            "mean_pos_err_mm": (sum(errs) / len(errs)) if errs else None,
            "pos_err_m_max": tol_pos,
            "rot_err_rad_max": tol_rot,
            "tcp_enabled": bool((tcp_used or {}).get("enabled"))
            if isinstance(tcp_used, dict)
            else None,
        },
        "points": rows,
        "compare": compare_rows,
        "snapshot": {
            "profile_id": (snap or {}).get("profile_id") if isinstance(snap, dict) else None,
            "viz": (snap or {}).get("viz") if isinstance(snap, dict) else None,
            "tool": (snap or {}).get("tool") if isinstance(snap, dict) else None,
            "store_path": (snap or {}).get("store_path") if isinstance(snap, dict) else None,
        }
        if snap
        else None,
        "measured_source": materials.get("measured_source") or "client_submitted",
        "ui_blurb": blurb,
        "acceptance_hint": {
            "pos_err_m_max": tol_pos,
            "rot_err_rad_max": tol_rot,
            "note": "法兰与 TCP 分别过门槛；无工具时 tcp.enabled=false，可只交 measured_flange",
        },
    }

    try:
        store = getattr(svc, "gplus_last_analyze", None) or {}
        store["G5"] = report
        svc.gplus_last_analyze = store
    except Exception:  # noqa: BLE001
        pass

    return GResult(
        ok=overall_ok,
        module_id="G5",
        mode=MODE_CLIENT,
        title=META.title,
        report=report,
        artifacts=[
            {
                "kind": "calib_report",
                "n_points": len(rows),
                "n_ok": n_ok,
                "gate": gate,
            }
        ],
        next_hw_steps=[
            "无工具：只填 measured_flange",
            "有工具：tcp + measured_flange + measured_tcp 对照",
        ],
        warnings=warnings,
        error=None if overall_ok else "法兰/TCP 残差未全部通过门槛",
    )


def run(svc: Any, *, params: Optional[dict[str, Any]] = None) -> GResult:
    _ = (svc, params)
    return GResult(
        ok=False,
        module_id="G5",
        mode=MODE_CLIENT,
        title=META.title,
        error="G5 为 client_submit：请 POST /api/gplus/modules/G5/analyze",
        report={
            "incomplete": True,
            "gate": "INCOMPLETE",
            "materials_schema": materials_schema(),
            "ui_blurb": "请 Client 备料交卷",
        },
        next_hw_steps=["Client 采点交卷"],
    )


def run_offline(svc: Any, *, params: Optional[dict[str, Any]] = None) -> GResult:
    return run(svc, params=params)


def hw_playbook() -> dict[str, Any]:
    steps = [
        {"ui": "加载构型", "api": "POST /api/runtime/load-profile"},
        {
            "ui": "选路径并备料",
            "api": "POST /api/ec616/g5/prepare-materials",
            "note": "材料含 tcp、measured_flange、measured_tcp",
        },
        {"ui": "交卷残差分析", "api": "POST /api/gplus/modules/G5/analyze"},
        {"ui": "（仅 fk_self）故意超差 FAIL 演示", "note": "manual 路径跳过"},
    ]
    return teach_book(
        module_id="G5",
        client_recipe="ec616_gplus_g5",
        steps=steps,
        teach_steps=[
            {
                "title": "Planner 加载构型",
                "body": "核对左栏机器人摘要与 TCP 定义；G5 分析依赖当前 FK 模型。",
                "api": "POST /api/runtime/load-profile",
                "expect": "构型已加载",
                "ui": "顶栏 elite_ec616",
            },
            {
                "title": "Client 示教采点备料",
                "body": "配方 ec616_gplus_g5：采集法兰/TCP 实测；无 measured 时 analyze 为 incomplete。",
                "api": "POST /api/ec616/g5/prepare-materials",
                "expect": "materials 含 tcp、measured_flange、measured_tcp",
                "ui": "arm-client 配方 G5",
            },
            {
                "title": "交卷 FK 残差分析",
                "body": "POST analyze；服务端对比模型与实测，不伪造测点。",
                "api": "POST /api/gplus/modules/G5/analyze",
                "expect": "残差报告；超差时 FAIL",
                "ui": "G+ G5「契约」看 schema",
            },
            {
                "title": "可选：故意超差演示",
                "body": "fk_self 路径可改实测制造 FAIL；manual 路径跳过本步。",
                "expect": "FAIL 时报告标明超差轴",
                "ui": "Client 交卷参数",
            },
        ],
        materials_schema=materials_schema(),
    )
