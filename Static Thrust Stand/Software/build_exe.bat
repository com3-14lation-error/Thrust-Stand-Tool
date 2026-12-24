@echo off
setlocal EnableExtensions
cd /d "%~dp0"
title PUSHPAK - Build "Pushpak Static Thrust Stand.exe"
rem Rebuilds the stand-alone program after the Python source changes.
rem Needs internet the first time (installs the build tools once).

set "BUILDENV=%LOCALAPPDATA%\PushpakThrustStand\build_venv"
if not exist "%BUILDENV%\Scripts\python.exe" (
  echo [SETUP] Creating build environment in %BUILDENV% ...
  py -3 -m venv "%BUILDENV%" 2>nul || python -m venv "%BUILDENV%"
  if errorlevel 1 goto :fail
)
echo [SETUP] Checking build tools ...
"%BUILDENV%\Scripts\python.exe" -m pip install --disable-pip-version-check -q PyQt6 pyqtgraph pyserial numpy pyinstaller pillow
if errorlevel 1 goto :fail

echo [BUILD] Icon ...
"%BUILDENV%\Scripts\python.exe" packaging\make_icon.py
if errorlevel 1 goto :fail
echo [BUILD] Program (takes 1-3 minutes) ...
"%BUILDENV%\Scripts\python.exe" -m PyInstaller --noconfirm --clean --distpath "%~dp0..\App" --workpath "%LOCALAPPDATA%\PushpakThrustStand\build_work_static" packaging\pushpak.spec
if errorlevel 1 goto :fail

echo.
echo [OK] Built: %~dp0..\App\Pushpak Static Thrust Stand.exe
echo      Logs are saved next to it, in the App folder.
pause
exit /b 0

:fail
echo.
echo [ERROR] Build failed. Scroll up for the reason.
pause
exit /b 1
