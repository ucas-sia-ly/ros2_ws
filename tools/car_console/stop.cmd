@echo off
cd /d "%~dp0"
"%~dp0runtime\python.exe" -m console.windows_launcher --stop
if errorlevel 1 pause
