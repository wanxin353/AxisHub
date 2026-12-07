@echo off
setlocal
chcp 65001 >nul
cd /d "%~dp0"
set "AXISHUB_PY=%~dp0..\..\本地ai部署\.venv\Scripts\python.exe"
if not exist "%AXISHUB_PY%" set "AXISHUB_PY=python"
"%AXISHUB_PY%" -c "import serial, faster_whisper, httpx, mcp"
if errorlevel 1 (
    "%AXISHUB_PY%" -m pip install -r requirements.txt
    if errorlevel 1 goto failed
)
"%AXISHUB_PY%" desktop.py
if errorlevel 1 goto failed
exit /b 0
:failed
echo AxisHub AI could not start.
pause
exit /b 1
