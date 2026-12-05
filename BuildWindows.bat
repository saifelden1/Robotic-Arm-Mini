@echo off
setlocal
cd /d "%~dp0"
if not defined ZIG set "ZIG=zig"
"%ZIG%" cc -target x86_64-windows-gnu -municode -Os -s -DARM_SETUP=1 scripts\windows\launcher.c -o RunFirst.exe
if errorlevel 1 exit /b 1
"%ZIG%" cc -target x86_64-windows-gnu -municode -Os -s -DARM_SETUP=0 scripts\windows\launcher.c -o RunGUI.exe
if errorlevel 1 exit /b 1
echo Built RunFirst.exe and RunGUI.exe (Windows x64).
