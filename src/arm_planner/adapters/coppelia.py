"""Optional CoppeliaSim adapter stub (enable per project confirmation)."""

from __future__ import annotations

from arm_planner.types import PlanResult, SceneState


class CoppeliaAdapter:
    name = "coppelia"

    def __init__(self) -> None:
        self._connected = False

    def start(self) -> None:
        raise NotImplementedError("Coppelia adapter requires confirmation-sheet enablement")

    def stop(self, for_shutdown: bool) -> None:
        self._connected = False

    def play(self, result: PlanResult) -> None:
        raise NotImplementedError

    def sync_scene(self, scene: SceneState) -> None:
        raise NotImplementedError