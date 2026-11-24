@echo off
setlocal
cd /d "%~dp0"
echo [arm-planner] win-win build entry
powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0packaging\build_windows.ps1" %*
set "EC=%ERRORLEVEL%"
echo.
echo Exit code %EC%. Press any key to close.
pause >nul
exit /b %EC%