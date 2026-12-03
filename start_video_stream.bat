@echo off
title TFLink V4.0 ESP-NOW Video Streamer
echo ===================================================
echo   Starting TFLink V4.0 ESP-NOW Video Streaming Hub
echo ===================================================
echo COM Port: COM8
echo Web Viewer: http://127.0.0.1:8080
echo.
py -3 scripts\espnow_video_server.py --port COM8 --gui
pause
