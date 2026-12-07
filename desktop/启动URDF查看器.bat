@echo off
chcp 65001 >nul
cd /d "%~dp0URDF查看器"
node server.cjs
pause
