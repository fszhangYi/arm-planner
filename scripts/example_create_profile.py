"""Example: create a user robot profile via POST /api/runtime/profiles, then plan.

Usage (arm already on :7050):

  set PYTHONPATH=src
  python scripts/example_create_profile.py
"""

from __future__ import annotations

import json
import urllib.request

BASE = "http://127.0.0.1:7050"


def _call(method: str, path: str, body: dict | None = None) -> dict:
    data = None if body is None else json.dumps(body).encode("utf-8")
    req = urllib.request.Request(
        BASE + path,
        data=data,
        method=method,
        headers={"Content-Type": "application/json"} if body is not None else {},
    )
    with urllib.request.urlopen(req, timeout=60) as resp:
        return json.loads(resp.read().decode("utf-8"))


def main() -> None:
    created = _call(
        "POST",
        "/api/runtime/profiles",
        {
            "id": "example_user_6r",
            "label": "示例用户六轴",
            "from_path": "config/examples/robot_dh_6r.yaml",
            "activate": True,
            "overwrite": True,
        },
    )
    print("created:", created.get("created", {}).get("id"), "ok=", created.get("ok"))

    scene = _call("GET", "/api/scene")
    scene["obstacles"] = scene.get("obstacles") or []
    _call("PUT", "/api/scene?persist=false", scene)
    print("scene obstacles:", len(scene.get("obstacles") or []))

    tool = _call("GET", "/api/model/tool")
    tool["enabled"] = True
    _call("PUT", "/api/model/tool", tool)
    print("tool:", tool.get("name"), "enabled=", tool.get("enabled"))

    plan = _call(
        "POST",
        "/api/plan/run",
        {
            "start": [0, 0, 0, 0, 0, 0],
            "goal": [-0.6, 0.3, 0.2, -0.2, 0.4, 0.1],
            "params": {"algorithm": "bi_rrt", "seed": 42, "timeout_s": 20},
        },
    )
    print(
        "plan success=",
        plan.get("success"),
        "path_len=",
        len(plan.get("path") or []),
        "job=",
        plan.get("job_id"),
    )


if __name__ == "__main__":
    main()
