"""G+ hw_playbook / teach_steps 统一构造。"""

from __future__ import annotations

from typing import Any, Optional


def _default_teach_steps(steps: Optional[list[dict[str, Any]]]) -> list[dict[str, Any]]:
    out: list[dict[str, Any]] = []
    for s in steps or []:
        title = str(s.get("ui") or s.get("api") or "步骤")
        bits: list[str] = []
        for key in ("note", "body"):
            if s.get(key):
                bits.append(str(s[key]))
        body = "；".join(bits) if bits else str(s.get("api") or "")
        ts: dict[str, Any] = {"title": title, "body": body}
        if s.get("api"):
            ts["api"] = s["api"]
        if s.get("ui"):
            ts["ui"] = s["ui"]
        out.append(ts)
    return out


def teach_book(
    *,
    module_id: str,
    client_recipe: Optional[str] = None,
    steps: Optional[list[dict[str, Any]]] = None,
    teach_steps: Optional[list[dict[str, Any]]] = None,
    **extra: Any,
) -> dict[str, Any]:
    """构造 hw_playbook 字典。

    steps: list of {ui, api, note?}
    teach_steps: list of {title, body, api?, expect?, ui?}
    Always include client_recipe and teach_steps (default from steps if missing).
    """
    steps = list(steps or [])
    ts = list(teach_steps) if teach_steps is not None else _default_teach_steps(steps)
    book: dict[str, Any] = {
        "module_id": module_id,
        "client_recipe": client_recipe,
        "steps": steps,
        "teach_steps": ts,
    }
    book.update(extra)
    return book