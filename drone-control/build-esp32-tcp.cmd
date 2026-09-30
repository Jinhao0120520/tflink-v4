@echo off
setlocal
call C:\Espressif\idf_cmd_init.bat esp-idf-20ee62e792ea89630ac6a777ab3ebc57
if errorlevel 1 exit /b 1
set "IDF_CCACHE_ENABLE=0"
set "TEMP=%~dp0build-temp"
set "TMP=%TEMP%"
if not exist "%TEMP%" mkdir "%TEMP%"
pushd "%~dp0esp32s3"
idf.py -DCCACHE_ENABLE=0 build
set "RESULT=%ERRORLEVEL%"
popd
pause
exit /b %RESULT%
