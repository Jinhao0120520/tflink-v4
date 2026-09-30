@echo off
setlocal DisableDelayedExpansion
set "LAUNCHER=%~dp0S3-TCP-Install-20260924\01-Flash-S3.cmd"
if exist "%LAUNCHER%" goto launch
echo [ERROR] Missing "%LAUNCHER%"
echo Extract S3-TCP-Install-20260924.zip into this directory first.
pause
exit /b 2
:launch
call "%LAUNCHER%" %*
exit /b %errorlevel%
