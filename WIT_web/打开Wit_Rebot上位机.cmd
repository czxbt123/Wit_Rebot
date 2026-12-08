@echo off
setlocal
cd /d "%~dp0"

set "WTZN_PYTHON=D:\software\miniforge3\envs\rebot\python.exe"
if not exist "%WTZN_PYTHON%" (
  echo [ERROR] Cannot find: %WTZN_PYTHON%
  echo Please check the Miniforge rebot environment.
  pause
  exit /b 1
)

echo Starting WTZN Motion Studio at http://127.0.0.1:8088 ...
"%WTZN_PYTHON%" Wit_Rebot_launcher.py

echo.
echo WTZN Motion Studio has stopped.
pause

