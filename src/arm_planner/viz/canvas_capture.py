"""Capture the real Three.js canvas via PyQt WebEngine (same assets as GUI)."""

from __future__ import annotations

import json
import os
import subprocess
import sys
import tempfile
from pathlib import Path
from typing import Any, Optional
from urllib.parse import urlencode


def build_render_url(
    base_url: str,
    *,
    source: str = "trajectory",
    speed: float = 1.0,
    fps: float = 24.0,
    width: int = 1920,
    height: int = 1080,
    cameras: list[Any] | None = None,
    layout: str = "grid",
    show_path: bool = True,
    show_traj: bool = True,
    max_duration_s: float = 60.0,
) -> str:
    cams: list[str] = []
    for c in cameras or ["iso"]:
        if isinstance(c, str):
            cams.append(c.strip())
        elif isinstance(c, dict):
            cams.append(str(c.get("id") or c.get("name") or "iso"))
    if not cams:
        cams = ["iso"]
    q = urlencode(
        {
            "source": "path" if str(source).lower() == "path" else "trajectory",
            "speed": str(speed),
            "fps": str(fps),
            "width": str(int(width)),
            "height": str(int(height)),
            "cameras": ",".join(cams[:4]),
            "layout": "sequence" if str(layout).lower() == "sequence" else "grid",
            "show_path": "1" if show_path else "0",
            "show_traj": "1" if show_traj else "0",
            "max_duration_s": str(max_duration_s),
        }
    )
    return f"{base_url.rstrip('/')}/render/video.html?{q}"


def capture_canvas_video_subprocess(
    *,
    base_url: str,
    out_path: str | Path,
    source: str = "trajectory",
    speed: float = 1.0,
    fps: float = 24.0,
    width: int = 1920,
    height: int = 1080,
    cameras: list[Any] | None = None,
    layout: str = "grid",
    show_path: bool = True,
    show_traj: bool = True,
    max_duration_s: float = 60.0,
    job_id: str = "video",
    timeout_s: float = 480.0,
) -> dict[str, Any]:
    """
    Spawn a dedicated PyQt WebEngine process that loads /render/video.html,
    grabs the live Three.js canvas, and writes an MP4.
    """
    url = build_render_url(
        base_url,
        source=source,
        speed=speed,
        fps=fps,
        width=width,
        height=height,
        cameras=cameras,
        layout=layout,
        show_path=show_path,
        show_traj=show_traj,
        max_duration_s=max_duration_s,
    )
    out = Path(out_path)
    out.parent.mkdir(parents=True, exist_ok=True)
    meta_path = Path(tempfile.gettempdir()) / f"arm_video_meta_{os.getpid()}.json"

    # High-res multicam + PNG frames need a long WebEngine budget
    n_cams = max(1, min(4, len(cameras or ["iso"])))
    est = float(timeout_s)
    if est < 300:
        est = 300.0
    est = max(est, 60.0 + float(max_duration_s) * float(fps) * n_cams * 0.35)

    cmd = [
        sys.executable,
        "-m",
        "arm_planner.viz.canvas_capture_worker",
        "--url",
        url,
        "--out",
        str(out),
        "--meta",
        str(meta_path),
        "--job-id",
        str(job_id),
        "--timeout",
        str(float(est)),
    ]
    env = os.environ.copy()
    # Ensure src package is importable for the worker
    root_src = str(Path(__file__).resolve().parents[2])
    prev = env.get("PYTHONPATH", "")
    env["PYTHONPATH"] = root_src + (os.pathsep + prev if prev else "")

    proc = subprocess.run(
        cmd,
        capture_output=True,
        text=True,
        timeout=max(60.0, float(est) + 60.0),
        env=env,
        check=False,
    )
    if proc.returncode != 0:
        err = (proc.stderr or proc.stdout or "").strip()
        raise RuntimeError(
            f"canvas capture worker failed ({proc.returncode}): {err[:1200]}"
        )
    if meta_path.is_file():
        try:
            meta = json.loads(meta_path.read_text(encoding="utf-8"))
        except Exception:
            meta = {}
        try:
            meta_path.unlink(missing_ok=True)
        except Exception:
            pass
    else:
        meta = {}
    if not out.is_file():
        raise RuntimeError("canvas capture did not produce MP4")
    meta.setdefault("path", str(out.resolve()))
    meta.setdefault("renderer", "canvas")
    meta.setdefault("ok", True)
    meta["size_bytes"] = out.stat().st_size
    return meta


def try_capture_canvas_video(**kwargs: Any) -> Optional[dict[str, Any]]:
    """Return canvas MP4 meta, or None if WebEngine capture is unavailable."""
    try:
        import PyQt5  # noqa: F401
        from PyQt5.QtWebEngineWidgets import QWebEngineView  # noqa: F401
    except Exception:
        return None
    try:
        return capture_canvas_video_subprocess(**kwargs)
    except Exception as exc:
        # Caller may fall back to pyvista
        raise RuntimeError(str(exc)) from exc
