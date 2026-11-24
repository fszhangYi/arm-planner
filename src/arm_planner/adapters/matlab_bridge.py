"""Optional MATLAB bridge stub."""

from __future__ import annotations

from arm_planner.types import PlanResult, SceneState


class MatlabBridgeAdapter:
    name = "matlab_bridge"

    def start(self) -> None:
        raise NotImplementedError("MATLAB bridge requires confirmation-sheet enablement")

    def stop(self, for_shutdown: bool) -> None:
        return None

    def play(self, result: PlanResult) -> None:
        raise NotImplementedError

    def sync_scene(self, scene: SceneState) -> None:
        raise NotImplementedError