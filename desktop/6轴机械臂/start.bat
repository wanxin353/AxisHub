@echo off
setlocal
cd /d "%~dp0"
if not exist "%~dp0dist\ArmConsole\ArmConsole.exe" goto source
if not "%~1"=="" goto run_with_args
start "" "%~dp0dist\ArmConsole\ArmConsole.exe"
exit /b 0
:run_with_args
"%~dp0dist\ArmConsole\ArmConsole.exe" %*
exit /b %errorlevel%
:source
python "%~dp0main.py" %*
if not errorlevel 1 exit /b 0
echo.
echo Startup failed. Install Python and run: python -m pip install -r requirements.txt
pause
exit /b 1
