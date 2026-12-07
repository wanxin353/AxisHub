@echo off
chcp 65001 >nul
cd /d "%~dp0"
python "6轴机械臂\main.py" --viewer
if errorlevel 1 pause
