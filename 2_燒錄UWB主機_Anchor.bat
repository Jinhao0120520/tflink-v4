@echo off
chcp 65001 >nul
cd /d "C:\Users\j1080\Documents\antigravity\splendid-pythagoras"
"%USERPROFILE%\.platformio\penv\Scripts\python.exe" scripts\uwb_flash_c3.py --role anchor
pause
