from __future__ import annotations

from typing import Callable

from arm_planner.planners.apf import APFPlanner
from arm_planner.planners.apf_rrt import APFRRTPlanner, BiAPFRRTPlanner
from arm_planner.planners.astar import AStarPlanner
from arm_planner.planners.bi_rrt import BiRRTPlanner
from arm_planner.planners.informed_rrt_star import InformedRRTStarPlanner
from arm_planner.planners.prm import PRMPlanner
from arm_planner.planners.rrt import RRTPlanner
from arm_planner.planners.rrt_star import RRTStarPlanner

_REGISTRY: dict[str, Callable[[], object]] = {}


def register(name: str, factory: Callable[[], object]) -> None:
    _REGISTRY[name] = factory


def register_defaults() -> None:
    defaults = {
        "astar": AStarPlanner,
        "prm": PRMPlanner,
        "apf": APFPlanner,
        "rrt": RRTPlanner,
        "rrt_star": RRTStarPlanner,
        "bi_rrt": BiRRTPlanner,
        "apf_rrt": APFRRTPlanner,
        "bi_apf_rrt": BiAPFRRTPlanner,
        "informed_rrt_star": InformedRRTStarPlanner,
    }
    for name, cls in defaults.items():
        if name not in _REGISTRY:
            register(name, cls)


def get_planner(name: str) -> object:
    register_defaults()
    if name not in _REGISTRY:
        raise KeyError(f"unknown algorithm: {name}")
    return _REGISTRY[name]()


def list_algorithms() -> list[str]:
    register_defaults()
    return sorted(_REGISTRY.keys())