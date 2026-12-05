@echo off
setlocal
cd /d "%~dp0"
if not exist "%~dp0.venv\Scripts\python.exe" (
    echo Run RunFirst.exe or RunFirst.bat first.
    pause
    exit /b 1
)
if not exist "%~dp0coding\gui\arm_gui.py" (
    echo GUI file missing. Keep the complete project folder together.
    pause
    exit /b 1
)
if not exist "%~dp0coding\gui\calibration.json" (
    echo calibration.json is missing. Restore the saved calibration before running.
    pause
    exit /b 1
)
"%~dp0.venv\Scripts\python.exe" "%~dp0coding\gui\arm_gui.py" %*
set "GUI_RESULT=%ERRORLEVEL%"
if not "%GUI_RESULT%"=="0" (
    echo.
    echo The GUI stopped with an error. Read the message above or rerun RunFirst.
    pause
)
exit /b %GUI_RESULT%
