@echo off
call C:\Espressif\idf_cmd_init.bat esp-idf-20ee62e792ea89630ac6a777ab3ebc57
if errorlevel 1 exit /b 1
pushd "%~dp0esp32s3"
idf.py build
set "BUILD_RESULT=%ERRORLEVEL%"
popd
pause
exit /b %BUILD_RESULT%
