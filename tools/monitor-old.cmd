@echo off
chcp 65001 >nul
cd /d "%~dp0.."
if not exist "logs" mkdir "logs"
powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0serial-monitor.ps1" -Port COM4 -Baud 921600 -Log "logs\old.log"
pause
