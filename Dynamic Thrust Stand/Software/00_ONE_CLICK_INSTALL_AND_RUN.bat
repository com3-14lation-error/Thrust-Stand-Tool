@echo off
setlocal EnableExtensions
cd /d "%~dp0"
title PUSHPAK - Automatic Setup
powershell.exe -NoProfile -ExecutionPolicy Bypass -File "%~dp0setup\PUSHPAK_BOOTSTRAP.ps1" -Mode InstallAndRun
if errorlevel 1 (
  echo.
  echo [ERROR] Setup or GUI failed. Please take a photo of the error above.
  pause
  exit /b 1
)
exit /b 0
