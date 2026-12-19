@echo off
setlocal
cd /d "%~dp0.."
python desktop\servo_debugger.py %*
if errorlevel 1 pause
