@echo off
cd /d "%~dp0"
set PY=python
where python >nul 2>nul || set PY=py
%PY% -c "import bleak, serial" 2>nul || %PY% -m pip install --quiet bleak pyserial
%PY% sensor_test.py
if errorlevel 1 pause
