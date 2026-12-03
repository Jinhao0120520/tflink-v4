@echo off
chcp 65001 >nul
cd /d "C:\Users\j1080\Documents\antigravity\splendid-pythagoras"
py -3.10 scripts\uwb_3d_viewer.py --http-port 8765
pause
