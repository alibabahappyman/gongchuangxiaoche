@echo off
cd /d "%~dp0"
python -B deploy\console.py
if errorlevel 1 pause
