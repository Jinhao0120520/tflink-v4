@echo off
setlocal DisableDelayedExpansion
chcp 65001 >nul
set "PACKAGE_DIR=%~dp0"
if not exist "%PACKAGE_DIR%runtime\python.exe" goto missing_runtime
if not exist "%PACKAGE_DIR%install_android.py" goto missing_script
if not exist "%PACKAGE_DIR%firmware\manifest.json" goto missing_firmware
"%PACKAGE_DIR%runtime\python.exe" -I -X utf8 "%PACKAGE_DIR%install_android.py" %*
set "RESULT=%ERRORLEVEL%"
if not "%RESULT%"=="0" echo [ERROR] Tool exited with code %RESULT%. Read the message above.
goto done
:missing_runtime
echo.
echo [ERROR] Python runtime is missing:
echo "%PACKAGE_DIR%runtime\python.exe"
echo.
echo Please EXTRACT ALL files from the ZIP first.
echo Do not run the CMD inside the ZIP or copy only this CMD.
echo Keep runtime, firmware, android and adb beside this CMD.
set "RESULT=2"
goto done
:missing_script
echo [ERROR] Missing "%PACKAGE_DIR%install_android.py"
echo Please extract the entire installation ZIP again.
set "RESULT=3"
goto done
:missing_firmware
echo [ERROR] Missing "%PACKAGE_DIR%firmware\manifest.json"
echo Please extract the entire installation ZIP again.
set "RESULT=4"
:done
echo.
pause
exit /b %RESULT%
