@echo off
setlocal
cd /d "%~dp0"
call "%~dp0env_python.bat" || goto :fail
set "PYTHONPATH=%~dp0src"
echo [arm-planner] desktop http://127.0.0.1:7050/
"%PYTHON%" -m arm_planner desktop --host 127.0.0.1 --port 7050 --no-ui
set "EC=%ERRORLEVEL%"
echo.
echo Exit code %EC%. Press any key to close.
pause >nul
exit /b %EC%
:fail
echo Exit code 9009. Press any key to close.
pause >nul
exit /b 9009