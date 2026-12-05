@echo off
rem Chay phan mem robot co vua (ban tong hop). Them tham so neu can, vi du: Chay.bat --port COM5
cd /d "%~dp0"
python -m final_app.main %*
if errorlevel 1 pause
