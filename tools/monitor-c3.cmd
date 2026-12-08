@echo off
chcp 65001 >nul
cd /d "%~dp0.."
if not exist "logs" mkdir "logs"
powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0serial-monitor.ps1" -Port COM3 -Baud 115200 -NoReset -Log "logs\c3.log"
pause
