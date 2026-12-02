@echo off
rem Double-click once: puts an "ESP32 Controller Mapper" shortcut on the Desktop and in the Start menu.
powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0make_shortcut.ps1"
pause
