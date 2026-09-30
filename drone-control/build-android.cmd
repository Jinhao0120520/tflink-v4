@echo off
set "JAVA_HOME=C:\Users\j1080\AppData\Local\Programs\Microsoft\jdk-17.0.20.1+1"
set "ANDROID_HOME=C:\Users\j1080\AppData\Local\Android\Sdk"
set "ANDROID_SDK_ROOT=%ANDROID_HOME%"
call "%~dp0app\gradlew.bat" -p "%~dp0app" testDebugUnitTest assembleDebug
pause
