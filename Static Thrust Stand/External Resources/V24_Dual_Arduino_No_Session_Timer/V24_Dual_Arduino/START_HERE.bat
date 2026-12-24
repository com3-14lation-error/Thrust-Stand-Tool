@echo off
cd /d "%~dp0"
title Nano Thrust + RPM - One Click
powershell.exe -NoProfile -ExecutionPolicy Bypass -File "%~dp0ONE_CLICK_SETUP.ps1" -Mode Run
if errorlevel 1 (echo. & echo See setup_log.txt for errors. & pause)
