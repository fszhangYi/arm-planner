"""Session-scoped local asset roots for temporary (API/case) robot meshes.

Builtin CS66 continues to use ``/models/cs66/...``.
Temporary models register absolute dirs/files from load-case / robot.yaml / tool.mesh_paths;
GUI fetches them via ``GET /api/runtime/assets/{root_id}/{rel}`` — no product-specific paths.
"""

from __future__ import annotations

import hashlib
import threading
from pathlib import Path
from typing import Optional


class SessionAssetRegistry:
    def __init__(self) -> None:
        self._lock = threading.RLock()
        self._roots: dict[str, Path] = {}

    def clear(self) -> None:
        with self._lock:
            self._roots.clear()

    def register_root(self, path: str | Path | None) -> Optional[str]:
        if not path:
            return None
        p = Path(path).resolve()
        if p.is_file():
            p = p.parent
        if not p.is_dir():
            return None
        key = hashlib.sha1(str(p).encode("utf-8")).hexdigest()[:12]
        with self._lock:
            self._roots[key] = p
        return key

    def register_file(self, path: str | Path | None) -> Optional[str]:
        """Register parent of a file; return public URL for that file if possible."""
        if not path:
            return None
        fp = Path(path).resolve()
        if not fp.is_file():
            return None
        root_id = self.register_root(fp.parent)
        if not root_id:
            return None
        return f"/api/runtime/assets/{root_id}/{fp.name}"

    def public_url(self, path: str | Path | None) -> Optional[str]:
        """Map absolute path under a registered root to ``/api/runtime/assets/...``."""
        if not path:
            return None
        s = str(path)
        if s.startswith("/api/") or s.startswith("/models/"):
            return s
        fp = Path(path)
        if not fp.is_absolute():
            # treat as already-public relative URL
            if s.startswith("/"):
                return s
            return None
        fp = fp.resolve()
        with self._lock:
            items = list(self._roots.items())
        for root_id, root in items:
            try:
                rel = fp.relative_to(root)
            except ValueError:
                continue
            return f"/api/runtime/assets/{root_id}/{rel.as_posix()}"
        # auto-register parent of existing file
        if fp.is_file():
            return self.register_file(fp)
        if fp.is_dir():
            rid = self.register_root(fp)
            return f"/api/runtime/assets/{rid}/" if rid else None
        return None

    def resolve(self, root_id: str, rel: str) -> Path:
        with self._lock:
            root = self._roots.get(str(root_id))
        if root is None:
            raise FileNotFoundError(f"unknown asset root: {root_id}")
        rel_path = Path(rel)
        if rel_path.is_absolute() or ".." in rel_path.parts:
            raise PermissionError("invalid asset path")
        out = (root / rel_path).resolve()
        try:
            out.relative_to(root)
        except ValueError as exc:
            raise PermissionError("asset path escapes root") from exc
        if not out.is_file():
            raise FileNotFoundError(str(out))
        return out

    def roots(self) -> dict[str, str]:
        with self._lock:
            return {k: str(v) for k, v in self._roots.items()}


# Process-wide registry used by PlanningService + FastAPI asset route.
SESSION_ASSETS = SessionAssetRegistry()
