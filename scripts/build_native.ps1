# Build arm_planner_native.pyd with VS 2022 BuildTools + pybind11
$ErrorActionPreference = "Stop"
$Root = Split-Path -Parent (Split-Path -Parent $MyInvocation.MyCommand.Path)
$VcVars = "C:\Program Files (x86)\Microsoft Visual Studio\2022\BuildTools\VC\Auxiliary\Build\vcvars64.bat"
if (-not (Test-Path $VcVars)) { throw "vcvars64.bat not found: $VcVars" }
$Py = (Get-Command python).Source
$OutDir = Join-Path $Root "src\arm_planner"

$bat = @"
@echo off
call "$VcVars" || exit /b 1
cd /d "$Root\native" || exit /b 1
"$Py" setup_native.py build_ext --inplace
if errorlevel 1 exit /b 1
for %%f in (arm_planner_native*.pyd) do copy /Y "%%f" "$OutDir\"
for %%f in (arm_planner_native*.pyd) do copy /Y "%%f" "$Root\native\"
cd /d "$Root"
set PYTHONPATH=src
"$Py" -c "from arm_planner.native_bridge import native_available, native_import_error; print('available', native_available()); print('err', native_import_error())"
"@
$tmp = Join-Path $env:TEMP "build_arm_native.bat"
Set-Content -Path $tmp -Value $bat -Encoding ASCII
cmd.exe /c $tmp
if ($LASTEXITCODE -ne 0) { throw "native build failed: $LASTEXITCODE" }
Write-Host "native build succeeded"
