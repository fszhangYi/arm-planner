"""G+ module contract — server services vs client-submit analysis."""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any, Optional, Protocol

# Modes:
# - server_service: Planner can run without HW materials (plan/traj already on server)
# - client_submit: Client prepares materials; server only analyzes
# - deferred: not implemented this branch
MODE_SERVER = "server_service"
MODE_CLIENT = "client_submit"
MODE_DEFERRED = "deferred"


@dataclass
class GMeta:
    id: str
    title: str
    gap_ref: str
    roi: str
    """highest | high | mid_high | mid | mid_low | low | lowest"""
    mode: str
    """server_service | client_submit | deferred"""
    summary: str
    missing: list[str] = field(default_factory=list)
    ui_hint: str = ""
    owner: str = ""
    """server | client — who prepares materials / runs HW"""


@dataclass
class GResult:
    ok: bool
    module_id: str
    mode: str
    title: str
    report: dict[str, Any] = field(default_factory=dict)
    artifacts: list[dict[str, Any]] = field(default_factory=list)
    next_hw_steps: list[str] = field(default_factory=list)
    warnings: list[str] = field(default_factory=list)
    error: Optional[str] = None

    def to_dict(self) -> dict[str, Any]:
        return {
            "ok": self.ok,
            "module_id": self.module_id,
            "mode": self.mode,
            "title": self.title,
            "report": self.report,
            "artifacts": self.artifacts,
            "next_hw_steps": self.next_hw_steps,
            "warnings": self.warnings,
            "error": self.error,
        }


class GModule(Protocol):
    META: GMeta

    def hw_playbook(self) -> dict[str, Any]:
        ...


def meta_dict(m: GMeta) -> dict[str, Any]:
    return {
        "id": m.id,
        "title": m.title,
        "gap_ref": m.gap_ref,
        "roi": m.roi,
        "mode": m.mode,
        "summary": m.summary,
        "missing": list(m.missing),
        "ui_hint": m.ui_hint,
        "owner": m.owner
        or ("client" if m.mode == MODE_CLIENT else "server"),
    }


def needs_client_submit(mode: str) -> bool:
    return str(mode) == MODE_CLIENT
