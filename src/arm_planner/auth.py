from __future__ import annotations

import hashlib
import hmac
import json
import os
import secrets
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Optional

from arm_planner.paths import config_dir, ensure_user_dirs, user_data_dir


@dataclass
class AuthConfig:
    enabled: bool = False
    username: str = "ccs"
    password_plain: Optional[str] = "Sbk12345"
    cookie_name: str = "arm_planner_session"
    ttl_s: int = 7 * 24 * 3600


_SESSIONS: dict[str, dict[str, Any]] = {}


def load_auth_config() -> AuthConfig:
    if os.environ.get("ARM_PLANNER_AUTH_DISABLED", "").lower() in {"1", "true", "yes"}:
        return AuthConfig(enabled=False)
    path = config_dir() / "host.json"
    data: dict[str, Any] = {}
    if path.exists():
        data = json.loads(path.read_text(encoding="utf-8"))
    pwd = data.get("password", "Sbk12345")
    if pwd is None or pwd == "":
        pwd = None
    return AuthConfig(
        enabled=bool(data.get("auth_enabled", False)),
        username=str(data.get("username") or "ccs"),
        password_plain=pwd,
        cookie_name=str(data.get("cookie_name") or "arm_planner_session"),
    )


def _hash_password(password: str, salt: Optional[str] = None, iterations: int = 120_000) -> str:
    salt = salt or secrets.token_hex(16)
    digest = hashlib.pbkdf2_hmac("sha256", password.encode("utf-8"), salt.encode("utf-8"), iterations)
    return f"pbkdf2_sha256${iterations}${salt}${digest.hex()}"


def _verify(password: str, encoded: str) -> bool:
    try:
        algo, iters, salt, dig = encoded.split("$", 3)
        if algo != "pbkdf2_sha256":
            return False
        check = _hash_password(password, salt=salt, iterations=int(iters))
        return hmac.compare_digest(check, encoded)
    except Exception:
        return False


def ensure_users_file(cfg: AuthConfig) -> Path:
    ensure_user_dirs()
    path = user_data_dir() / "config" / "users.json"
    path.parent.mkdir(parents=True, exist_ok=True)
    if not path.exists() and cfg.password_plain:
        payload = {
            "users": [
                {
                    "username": cfg.username,
                    "password": _hash_password(cfg.password_plain),
                }
            ]
        }
        path.write_text(json.dumps(payload, indent=2), encoding="utf-8")
    return path


def authenticate(username: str, password: str, cfg: Optional[AuthConfig] = None) -> bool:
    cfg = cfg or load_auth_config()
    if not cfg.enabled:
        return True
    path = ensure_users_file(cfg)
    if not path.exists():
        return bool(cfg.password_plain and username == cfg.username and password == cfg.password_plain)
    data = json.loads(path.read_text(encoding="utf-8"))
    for user in data.get("users") or []:
        if user.get("username") == username:
            return _verify(password, str(user.get("password") or ""))
    return False


def create_session(username: str, cfg: Optional[AuthConfig] = None) -> str:
    cfg = cfg or load_auth_config()
    token = secrets.token_urlsafe(24)
    _SESSIONS[token] = {"username": username, "expires": time.time() + cfg.ttl_s}
    return token


def get_session(token: Optional[str], cfg: Optional[AuthConfig] = None) -> Optional[dict[str, Any]]:
    cfg = cfg or load_auth_config()
    if not cfg.enabled:
        return {"username": "anonymous", "auth_disabled": True}
    if not token:
        return None
    sess = _SESSIONS.get(token)
    if not sess:
        return None
    if time.time() > float(sess["expires"]):
        _SESSIONS.pop(token, None)
        return None
    sess["expires"] = time.time() + cfg.ttl_s
    return sess


def destroy_session(token: Optional[str]) -> None:
    if token:
        _SESSIONS.pop(token, None)