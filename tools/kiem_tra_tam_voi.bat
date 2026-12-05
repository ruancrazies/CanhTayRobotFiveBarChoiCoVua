@echo off
cd /d "%~dp0.."
python -m final_app.main --no-gui > docs\hinh_bao_cao\kiem_tra_tam_voi.txt 2>&1
