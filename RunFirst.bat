@echo off
setlocal
cd /d "%~dp0"
echo Robotic Arm - first-time setup
powershell.exe -NoLogo -NoProfile -ExecutionPolicy Bypass -File "%~dp0scripts\windows\setup.ps1"
set "SETUP_RESULT=%ERRORLEVEL%"
echo.
if not "%SETUP_RESULT%"=="0" echo Setup did not finish. Read the message above before retrying.
pause
exit /b %SETUP_RESULT%
