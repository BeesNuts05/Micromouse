@echo off
title Micromouse
powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0files\launcher.ps1"
if errorlevel 1 pause
