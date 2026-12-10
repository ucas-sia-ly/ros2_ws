@echo off
cd /d "%~dp0"
start "" "%~dp0runtime\pythonw.exe" -m console.windows_launcher
