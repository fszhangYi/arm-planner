from __future__ import annotations

from typing import Optional

from arm_planner.service import PlanningService

_service: Optional[PlanningService] = None


def get_service() -> PlanningService:
    global _service
    if _service is None:
        _service = PlanningService()
    return _service


def set_service(service: PlanningService) -> None:
    global _service
    _service = service