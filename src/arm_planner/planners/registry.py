from __future__ import annotations

from typing import Callable

from arm_planner.planners.rrt import RRTPlanner

_REGISTRY: dict[str, Callable[[], object]] = {}


def register(name: str, factory: Callable[[], object]) -> None:
    _REGISTRY[name] = factory


def register_defaults() -> None:
    if "rrt" not in _REGISTRY:
        register("rrt", RRTPlanner)


def get_planner(name: str) -> object:
    register_defaults()
    if name not in _REGISTRY:
        raise KeyError(f"unknown algorithm: {name}")
    return _REGISTRY[name]()


def list_algorithms() -> list[str]:
    register_defaults()
    return sorted(_REGISTRY.keys())