# Windows -> Windows packaging entry for arm-planner.
# Follows pyqt-web-win-win-package conventions. Full PyInstaller wiring is staged here;
# run on a machine with official CPython (not Miniconda Qt).

$ErrorActionPreference = "Stop"
$Root = Split-Path -Parent $PSScriptRoot
Set-Location $Root

Write-Host "[arm-planner] packaging root: $Root"

$Stamp = Get-Date -Format "yyyyMMdd-HHmmss"
$OutDir = Join-Path $Root "release"
New-Item -ItemType Directory -Force -Path $OutDir | Out-Null

$Spec = Join-Path $PSScriptRoot "arm_planner.spec"
if (-not (Test-Path $Spec)) {
    Write-Error "Missing packaging/arm_planner.spec"
}

# Prefer project-local official CPython if present; otherwise current python.
$Py = $env:ARM_PLANNER_BUILD_PYTHON
if (-not $Py) {
    $Py = (Get-Command python -ErrorAction SilentlyContinue | Select-Object -First 1).Source
}
if (-not $Py) {
    Write-Error "No python found. Set ARM_PLANNER_BUILD_PYTHON to official CPython path."
}

Write-Host "[arm-planner] using python: $Py"
& $Py -c "import sys; print(sys.version); print(sys.base_prefix)"
$base = & $Py -c "import sys; print(sys.base_prefix)"
if ($base -match "(?i)\\miniconda|\\anaconda|\\conda\\") {
    Write-Error "Refuse conda Python for WebEngine packaging. Use official CPython."
}

# Ensure pyinstaller available in this interpreter.
& $Py -m pip install -U pip pyinstaller
& $Py -m pip install -r (Join-Path $Root "requirements.txt")

$env:ARM_PLANNER_PACK_STAMP = $Stamp
& $Py -m PyInstaller --noconfirm --clean $Spec
if ($LASTEXITCODE -ne 0) {
    Write-Error "PyInstaller failed with code $LASTEXITCODE"
}

Write-Host "[arm-planner] build finished. Check dist/ and release/ for stamped artifacts ($Stamp)."
Write-Host "If WebEngine page is blank in onefile mode, switch spec to onedir (see detailed design P4)."