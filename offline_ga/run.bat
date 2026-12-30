@echo off
cd /d "%~dp0"
python scheduler.py
if not errorlevel 1 start "" "output\dashboard.png"
pause
