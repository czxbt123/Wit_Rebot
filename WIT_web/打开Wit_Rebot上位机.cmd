@echo off
setlocal
cd /d "%~dp0"

echo Starting WiT Motion Studio...
powershell.exe -NoProfile -ExecutionPolicy Bypass -File "%~dp0Wit_Rebot_start_windows.ps1"
if errorlevel 1 (
  echo.
  echo [ERROR] Startup failed. See the message above.
  pause
)

