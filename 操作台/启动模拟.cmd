@echo off
cd /d "%~dp0"
python panel_server.py --open %*
if errorlevel 1 pause
