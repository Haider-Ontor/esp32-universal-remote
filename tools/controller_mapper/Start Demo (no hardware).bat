@echo off
rem Try the app without hardware (simulated car and pad).
cd /d "%~dp0"
python controller_mapper.py --demo
if errorlevel 1 pause
