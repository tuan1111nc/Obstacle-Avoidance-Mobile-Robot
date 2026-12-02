@echo off
title xe_dua Bluetooth
cd /d "%~dp0"
python src\tools\bt_term.py %*
pause
