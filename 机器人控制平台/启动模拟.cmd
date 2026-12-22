@echo off
setlocal
cd /d "%~dp0"
if not exist "panel_sim.exe" (
  echo Missing panel_sim.exe. Extract the entire ZIP before starting.
  pause
  exit /b 1
)
python -c "import sys; sys.exit(sys.version_info < (3,8))" >nul 2>&1
if not errorlevel 1 (
  python -B -X utf8 panel_server.py --open %*
  goto finish
)
py -3 -c "import sys; sys.exit(sys.version_info < (3,8))" >nul 2>&1
if not errorlevel 1 (
  py -3 -B -X utf8 panel_server.py --open %*
  goto finish
)
echo Install Python 3.8 or newer, then run this file again.
pause
exit /b 1
:finish
if errorlevel 1 (
  pause
  exit /b 1
)
