"""Known execution adapters and construction from a user-uploaded binding."""
from __future__ import annotations

import inspect
from typing import Any

from arm_planner.adapters.cs66_servoj import Cs66ServojAdapter
from arm_planner.adapters.cs66_trajectory import Cs66TrajectoryAdapter
from arm_planner.adapters.ec616_tt import Ec616TtAdapter

_CLASSES = {
    Cs66ServojAdapter.id: Cs66ServojAdapter,
    Cs66TrajectoryAdapter.id: Cs66TrajectoryAdapter,
    Ec616TtAdapter.id: Ec616TtAdapter,
}

# Fields a profile may persist besides adapter_id (no executable payload).
ADAPTER_OPT_KEYS = (
    "robot_ip",
    "primary_port",
    "robot_tcp_port",
    "monitor_port",
    "servoj_time",
    "tt_t",
    "max_delta_deg",
    "response_enable",
    "stream_max_rad_s",
    "blend_radius",
    "waypoint_stride",
    "joint_offset_rad",
    "joint_signs",
    "require_rtsi",
    "servoj_lookahead_time",
    "servoj_gain",
    "servoj_timeout_ms",
    "timeout_ms",
    "notes",
)


def known_adapter_ids() -> list[str]:
    return list(_CLASSES.keys())


def build_adapter(adapter_id: str, **opts: Any) -> Any:
    cls = _CLASSES.get(str(adapter_id))
    if cls is None:
        raise KeyError(adapter_id)
    params = inspect.signature(cls.__init__).parameters
    kwargs = {}
    for key, value in opts.items():
        if key in ADAPTER_OPT_KEYS and key in params and value is not None:
            kwargs[key] = value
    return cls(**kwargs)


def describe_adapter(adapter_id: str, **opts: Any) -> dict[str, Any]:
    adapter = build_adapter(adapter_id, **opts)
    info = adapter.describe()
    info["id"] = adapter.id
    info["label"] = adapter.label
    info["vendor"] = adapter.vendor
    return info
