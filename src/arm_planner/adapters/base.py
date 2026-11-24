from __future__ import annotations

from typing import Protocol

from arm_planner.types import PlanResult, SceneState


class Adapter(Protocol):
    name: str

    def start(self) -> None: ...

    def stop(self, for_shutdown: bool) -> None: ...

    def play(self, result: PlanResult) -> None: ...

    def sync_scene(self, scene: SceneState) -> None: ...