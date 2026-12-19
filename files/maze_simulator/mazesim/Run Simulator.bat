@echo off
cd /d "%~dp0"
python maze_sim.py mazes\example_16x16.json
if errorlevel 1 py maze_sim.py mazes\example_16x16.json
pause
