@echo off
rem Double-click to start the controller mapper. Close the Arduino Serial Monitor first.
cd /d "%~dp0"
python controller_mapper.py %*
if errorlevel 1 pause
