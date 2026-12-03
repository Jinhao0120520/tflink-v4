@echo off
chcp 65001 >nul
echo Starting Zero-RF Wired USB Video + TELEM2 MAVLink Viewer (COM35 -> http://127.0.0.1:8088)...
start "" "http://127.0.0.1:8088"
"%USERPROFILE%\.platformio\penv\Scripts\python.exe" "%~dp0scripts\usb_wired_vision_viewer.py" --port COM35 --http-port 8088
