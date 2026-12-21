@echo off
cd /d "%~dp0"
python web_app.py --source usb --usb-device 0 %*
pause
