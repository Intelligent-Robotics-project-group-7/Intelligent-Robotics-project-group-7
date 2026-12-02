@echo off
chcp 65001 >nul
REM ZH: Windows 离线界面演示；真实 ROS 数据请在 Ubuntu 启动服务。
REM EN: Offline Windows preview; start the server on Ubuntu for real ROS data.
cd /d "%~dp0"
py -3 server.py --demo --host 127.0.0.1 --port 8080
pause
