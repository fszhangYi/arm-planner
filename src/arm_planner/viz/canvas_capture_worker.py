"""PyQt WebEngine worker: open /render/video.html and encode canvas JPEG frames to MP4."""

from __future__ import annotations

import argparse
import base64
import json
import sys
from pathlib import Path
from typing import Any


def _encode_payload(payload: dict[str, Any], out: Path, job_id: str) -> dict[str, Any]:
    import cv2
    import numpy as np

    from arm_planner.viz.video_export import encode_rgb_frames_to_video

    frames_b64 = payload.get("frames") or []
    rgb_list = []
    for item in frames_b64:
        if not isinstance(item, str) or not item:
            continue
        raw = base64.b64decode(item)
        arr = np.frombuffer(raw, dtype=np.uint8)
        bgr = cv2.imdecode(arr, cv2.IMREAD_COLOR)
        if bgr is None:
            continue
        rgb_list.append(cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB))
    if not rgb_list:
        raise RuntimeError("no decodable canvas frames")
    return encode_rgb_frames_to_video(
        rgb_list,
        fps=float(payload.get("fps") or 24),
        out_path=out,
        job_id=job_id,
    )


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="arm_planner.viz.canvas_capture_worker")
    parser.add_argument("--url", required=True)
    parser.add_argument("--out", required=True)
    parser.add_argument("--meta", required=True)
    parser.add_argument("--job-id", default="canvas")
    parser.add_argument("--timeout", type=float, default=180.0)
    args = parser.parse_args(argv)

    try:
        from PyQt5.QtCore import QTimer, QUrl
        from PyQt5.QtWebEngineWidgets import QWebEngineView
        from PyQt5.QtWidgets import QApplication
    except Exception as exc:  # noqa: BLE001
        print(f"PyQt WebEngine unavailable: {exc}", file=sys.stderr)
        return 2

    out = Path(args.out)
    meta_path = Path(args.meta)
    app = QApplication.instance() or QApplication(sys.argv)

    view = QWebEngineView()
    # Visible size matters for WebGL; keep off to the side but shown.
    view.resize(1920, 1080)
    view.setWindowTitle("arm-planner canvas capture")
    view.show()

    state: dict[str, Any] = {"done": False, "payload": None, "error": None}

    def finish(code: int = 0) -> None:
        app.exit(code)

    def on_payload(raw: Any) -> None:
        if state["done"]:
            return
        if not raw:
            return
        try:
            payload = json.loads(raw) if isinstance(raw, str) else raw
        except Exception as exc:  # noqa: BLE001
            state["error"] = f"bad json: {exc}"
            state["done"] = True
            finish(3)
            return
        if not isinstance(payload, dict):
            return
        if payload.get("ok") is False:
            state["error"] = str(payload.get("error") or "capture failed")
            state["done"] = True
            finish(4)
            return
        if not payload.get("frames"):
            return
        state["payload"] = payload
        state["done"] = True
        try:
            meta = _encode_payload(payload, out, args.job_id)
            meta_path.write_text(
                json.dumps(meta, ensure_ascii=False, indent=2), encoding="utf-8"
            )
            finish(0)
        except Exception as exc:  # noqa: BLE001
            state["error"] = str(exc)
            print(str(exc), file=sys.stderr)
            finish(5)

    def poll() -> None:
        if state["done"]:
            return
        view.page().runJavaScript(
            "window.__ARM_VIDEO_READY__ ? JSON.stringify(window.__ARM_VIDEO__) : null",
            on_payload,
        )
        if not state["done"]:
            QTimer.singleShot(400, poll)

    def on_load(ok: bool) -> None:
        if not ok:
            state["error"] = "page load failed"
            print(state["error"], file=sys.stderr)
            finish(6)
            return
        QTimer.singleShot(800, poll)

    view.loadFinished.connect(on_load)
    view.load(QUrl(args.url))
    QTimer.singleShot(int(max(10.0, float(args.timeout)) * 1000), lambda: finish(7))

    code = app.exec_()
    if code != 0 and state.get("error"):
        print(state["error"], file=sys.stderr)
    if code == 7 and not state["done"]:
        print("canvas capture timeout", file=sys.stderr)
        return 7
    return int(code)


if __name__ == "__main__":
    raise SystemExit(main())
