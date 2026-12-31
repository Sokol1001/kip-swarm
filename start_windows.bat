@echo off
cd /d "%~dp0"
where py >nul 2>nul
if errorlevel 1 (python operator_screen.py %*) else (py operator_screen.py %*)
pause
