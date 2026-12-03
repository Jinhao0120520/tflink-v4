@echo off
title TFLink V4.0 - 4K RTSP Corridor Minecraft Voxel SLAM
cd /d "%~dp0"
echo ========================================================
echo    Starting 4K RTSP Corridor 4D Minecraft Voxel SLAM
echo    Source: rtsp://admin:admin@192.168.1.108:554/...
echo ========================================================
py -3 scripts/rtsp_corridor_voxel_slam.py --url "rtsp://admin:admin@192.168.1.108:554/cam/realmonitor?channel=1&subtype=0"
pause
