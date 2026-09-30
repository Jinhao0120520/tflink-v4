@echo off
powershell.exe -NoProfile -ExecutionPolicy Bypass -File "%~dp0setup-user-environment.ps1"
if errorlevel 1 (
  echo.
  echo Environment setup failed.
  pause
  exit /b 1
)
echo.
pause
