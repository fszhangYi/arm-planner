# -*- mode: python ; coding: utf-8 -*-
# Staged PyInstaller spec for arm-planner (P4). Prefer official CPython build env.

import os
from pathlib import Path

ROOT = Path(SPECPATH).resolve().parent.parent
SRC = ROOT / "src"
STATIC = SRC / "arm_planner" / "web" / "static"
CONFIG = ROOT / "config"
STAMP = os.environ.get("ARM_PLANNER_PACK_STAMP", "dev")

hiddenimports = [
    "uvicorn.logging",
    "uvicorn.loops",
    "uvicorn.loops.auto",
    "uvicorn.protocols",
    "uvicorn.protocols.http",
    "uvicorn.protocols.http.auto",
    "uvicorn.protocols.websockets",
    "uvicorn.protocols.websockets.auto",
    "uvicorn.lifespan",
    "uvicorn.lifespan.on",
    "arm_planner",
    "arm_planner.web.server",
    "arm_planner.desktop_entry",
    "PyQt5.QtWebEngineWidgets",
    "PyQt5.QtWebEngineCore",
]

datas = []
if STATIC.exists():
    datas.append((str(STATIC), "arm_planner/web/static"))
if CONFIG.exists():
    datas.append((str(CONFIG), "config"))

block_cipher = None

a = Analysis(
    [str(SRC / "arm_planner" / "desktop_entry.py")],
    pathex=[str(SRC)],
    binaries=[],
    datas=datas,
    hiddenimports=hiddenimports,
    hookspath=[],
    hooksconfig={},
    runtime_hooks=[str(Path(SPECPATH) / "rthook_dll.py")],
    excludes=[],
    win_no_prefer_redirects=False,
    win_private_assemblies=False,
    cipher=block_cipher,
    noarchive=False,
)

# Drop problematic system/conda shims if collected.
a.binaries = [
    b
    for b in a.binaries
    if not (
        Path(b[0]).name.startswith("api-ms-win-")
        or Path(b[0]).name.lower() == "ucrtbase.dll"
        or ("miniconda" in str(b[1]).lower())
        or ("anaconda" in str(b[1]).lower())
        or ("\\conda\\" in str(b[1]).lower())
    )
]

pyz = PYZ(a.pure, a.zipped_data, cipher=block_cipher)

exe = EXE(
    pyz,
    a.scripts,
    a.binaries,
    a.zipfiles,
    a.datas,
    [],
    name=f"ArmPlanner-{STAMP}",
    debug=False,
    bootloader_ignore_signals=False,
    strip=False,
    upx=False,
    upx_exclude=[],
    runtime_tmpdir=None,
    console=False,
    disable_windowed_traceback=False,
    argv_emulation=False,
    target_arch=None,
    codesign_identity=None,
    entitlements_file=None,
)
