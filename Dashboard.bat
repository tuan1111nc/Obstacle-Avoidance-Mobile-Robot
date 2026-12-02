@echo off
rem Mo bang theo doi xe_dua bang Edge (Web Serial chi co tren Edge/Chrome)
start "" msedge "%~dp0src\tools\dashboard.html"
if errorlevel 1 start "" "%~dp0src\tools\dashboard.html"
