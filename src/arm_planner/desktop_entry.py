from __future__ import annotations

import argparse
import logging
import sys
import threading
import time
import traceback
import urllib.request
from typing import Optional

from arm_planner.paths import ensure_user_dirs, examples_dir, local_app_dir, startup_log_path
from arm_planner.runtime.shutdown import bind, install_signal_handlers, request_shutdown
from arm_planner.service import PlanningService
from arm_planner.web.deps import set_service
from arm_planner.web.server import create_app


def _setup_logging() -> None:
    ensure_user_dirs()
    log_path = startup_log_path()
    logging.basicConfig(
        level=logging.INFO,
        format="%(asctime)s %(levelname)s %(message)s",
        handlers=[logging.FileHandler(log_path, encoding="utf-8")],
    )
    if sys.stdout is None or sys.stderr is None:
        # windowed mode
        sys.stdout = open(log_path, "a", encoding="utf-8")  # noqa: SIM115
        sys.stderr = sys.stdout


def _wait_health(url: str, timeout_s: float = 20.0) -> None:
    deadline = time.time() + timeout_s
    last_err: Optional[Exception] = None
    while time.time() < deadline:
        try:
            with urllib.request.urlopen(url, timeout=1.0) as resp:
                if resp.status == 200:
                    return
        except Exception as exc:  # noqa: BLE001
            last_err = exc
            time.sleep(0.2)
    raise RuntimeError(f"health check failed for {url}: {last_err}")


def _message_box(title: str, text: str) -> None:
    try:
        import ctypes

        ctypes.windll.user32.MessageBoxW(0, text, title, 0x10)
    except Exception:
        logging.error("%s: %s", title, text)


def run_desktop(host: str = "127.0.0.1", port: int = 7050, use_ui: bool = True) -> int:
    _setup_logging()
    install_signal_handlers()

    svc = PlanningService()
    set_service(svc)
    ex = examples_dir()
    try:
        from arm_planner.paths import read_last_profile_id

        last = read_last_profile_id() or "demo_6r"
        if last == "elite_cs66":
            case = ex / "cs66"
            svc.load_examples_bundle(
                case / "robot_cs66.yaml",
                case / "scene_cs66.yaml",
                case / "plan_defaults.yaml",
                profile_id="elite_cs66",
            )
        else:
            svc.load_examples_bundle(
                ex / "robot_dh_6r.yaml",
                ex / "scene_table.yaml",
                ex / "plan_defaults.yaml",
                profile_id="demo_6r",
            )
    except Exception:
        logging.exception("load examples failed")

    app = create_app(svc)

    import uvicorn

    config = uvicorn.Config(app, host=host, port=port, log_level="info")
    server = uvicorn.Server(config)
    server.install_signal_handlers = lambda: None  # type: ignore[method-assign]
    bind(server=server, on_stop=lambda: svc.request_cancel())

    thread = threading.Thread(target=server.run, name="arm-planner-uvicorn", daemon=True)
    thread.start()

    open_host = "127.0.0.1" if host in {"0.0.0.0", "::"} else host
    health_url = f"http://{open_host}:{port}/api/health"
    page_url = f"http://{open_host}:{port}/"
    print(f"[arm-planner] GUI     {page_url}")
    print(f"[arm-planner] Swagger http://{open_host}:{port}/docs")
    print(f"[arm-planner] API     http://{open_host}:{port}/api")
    try:
        _wait_health(health_url)
    except Exception as exc:
        _message_box("arm-planner", f"后端未就绪:\n{exc}")
        return 1

    if not use_ui:
        import webbrowser

        webbrowser.open(page_url)
        try:
            while thread.is_alive():
                time.sleep(0.5)
        except KeyboardInterrupt:
            request_shutdown()
        return 0

    try:
        from PyQt5.QtCore import QUrl
        from PyQt5.QtWebEngineWidgets import QWebEngineProfile, QWebEngineView
        from PyQt5.QtWidgets import QApplication, QMainWindow
    except Exception as exc:
        logging.exception("PyQt WebEngine unavailable, fallback browser")
        _message_box("arm-planner", f"PyQt WebEngine 不可用，改用系统浏览器。\n{exc}")
        import webbrowser

        webbrowser.open(page_url)
        try:
            while thread.is_alive():
                time.sleep(0.5)
        except KeyboardInterrupt:
            request_shutdown()
        return 0

    qt_app = QApplication(sys.argv)
    profile = QWebEngineProfile.defaultProfile()
    cache = local_app_dir() / "cache"
    storage = local_app_dir() / "storage"
    cache.mkdir(parents=True, exist_ok=True)
    storage.mkdir(parents=True, exist_ok=True)
    # clear old cache best-effort
    for p in cache.glob("*"):
        try:
            if p.is_file():
                p.unlink()
        except Exception:
            pass
    profile.setCachePath(str(cache))
    profile.setPersistentStoragePath(str(storage))
    profile.setHttpAcceptLanguage("zh-CN,zh;q=0.9,en;q=0.8")

    window = QMainWindow()
    window.setWindowTitle("arm-planner")
    window.resize(1280, 800)
    view = QWebEngineView(window)
    window.setCentralWidget(view)

    def on_close(event) -> None:  # noqa: ANN001
        request_shutdown()
        event.accept()

    window.closeEvent = on_close  # type: ignore[method-assign]
    view.loadFinished.connect(
        lambda ok: None if ok else _message_box("arm-planner", f"页面加载失败:\n{page_url}")
    )
    view.setUrl(QUrl(page_url))
    window.show()
    code = qt_app.exec_()
    request_shutdown()
    return int(code)


def main(argv: Optional[list[str]] = None) -> int:
    parser = argparse.ArgumentParser(prog="arm_planner.desktop")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=7050)
    parser.add_argument("--ui", action="store_true", help="embed PyQt WebEngine window")
    parser.add_argument("--no-ui", action="store_true", help="open system browser only")
    args = parser.parse_args(argv)
    use_ui = True
    if args.no_ui:
        use_ui = False
    if args.ui:
        use_ui = True
    try:
        return run_desktop(host=args.host, port=args.port, use_ui=use_ui)
    except Exception:
        _setup_logging()
        logging.error(traceback.format_exc())
        _message_box("arm-planner", traceback.format_exc()[-1000:])
        return 1


if __name__ == "__main__":
    raise SystemExit(main())