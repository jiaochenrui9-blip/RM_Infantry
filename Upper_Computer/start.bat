@echo off
chcp 65001 >nul
cd /d %~dp0
echo RM-Link 上位机: http://localhost:8765  (关闭本窗口即退出)
start "" http://localhost:8765
python -m http.server 8765 --bind 127.0.0.1 || py -m http.server 8765 --bind 127.0.0.1
pause
