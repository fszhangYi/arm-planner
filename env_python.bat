@echo off
set "PYTHON="
if exist "%USERPROFILE%\miniconda3\python.exe" set "PYTHON=%USERPROFILE%\miniconda3\python.exe"
if not defined PYTHON if exist "%USERPROFILE%\Miniconda3\python.exe" set "PYTHON=%USERPROFILE%\Miniconda3\python.exe"
if not defined PYTHON if exist "%LOCALAPPDATA%\miniconda3\python.exe" set "PYTHON=%LOCALAPPDATA%\miniconda3\python.exe"
if not defined PYTHON if exist "%USERPROFILE%\anaconda3\python.exe" set "PYTHON=%USERPROFILE%\anaconda3\python.exe"
if not defined PYTHON (
  for /f "delims=" %%i in ('py -3 -c "import sys; print(sys.executable)" 2^>nul') do set "PYTHON=%%i"
)
if not defined PYTHON (
  for /f "delims=" %%i in ('where python 2^>nul') do (
    set "PYTHON=%%i"
    goto :found
  )
)
:found
if not defined PYTHON (
  echo [arm-planner] python.exe not found. Checked miniconda/anaconda, py -3, PATH.
  exit /b 9009
)
exit /b 0