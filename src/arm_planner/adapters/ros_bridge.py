"""Optional ROS / MoveIt bridge stub."""

from __future__ import annotations

from arm_planner.types import PlanResult, SceneState


class RosBridgeAdapter:
    name = "ros_bridge"

    def start(self) -> None:
        raise NotImplementedError("ROS bridge requires confirmation-sheet enablement")

    def stop(self, for_shutdown: bool) -> None:
        return None

    def play(self, result: PlanResult) -> None:
        raise NotImplementedError

    def sync_scene(self, scene: SceneState) -> None:
        raise NotImplementedError