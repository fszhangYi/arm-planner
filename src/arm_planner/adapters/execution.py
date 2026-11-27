"""Vendor-neutral execution adapter contract (plan → controller command stream)."""

from __future__ import annotations

from typing import Any, Optional, Protocol

from arm_planner.types import TimedTrajectory


class ExecutionAdapter(Protocol):
    """Translate / (later) stream a TimedTrajectory to a specific arm controller."""

    id: str
    label: str
    vendor: str

    def describe(self) -> dict[str, Any]:
        """Static capability / protocol summary for UI catalogs."""
        ...

    def translate(
        self,
        traj: TimedTrajectory,
        *,
        include_commands: bool = True,
        max_commands: int = 80,
        **opts: Any,
    ) -> dict[str, Any]:
        """
        Dry translation of planner trajectory → controller-facing command stream.

        Must not talk to hardware. Used by the Adapter preview UI.
        """
        ...

    def play(self, traj: TimedTrajectory, **opts: Any) -> dict[str, Any]:
        """Live / dry-run execution. May raise if hardware path is not enabled."""
        ...

    def stop(self, for_shutdown: bool = False) -> None:
        ...


def adapter_catalog_entry(adapter: ExecutionAdapter) -> dict[str, Any]:
    info = adapter.describe()
    return {
        "id": adapter.id,
        "label": adapter.label,
        "vendor": adapter.vendor,
        "preview": True,
        "live": bool(info.get("live_ready", False)),
        "info": info,
    }
