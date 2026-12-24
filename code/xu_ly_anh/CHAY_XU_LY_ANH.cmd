@echo off
setlocal
chcp 65001 >nul
cd /d "%~dp0"
set "PY=python"
if exist "%~dp0..\TOOL_TICH_HOP\.venv\Scripts\python.exe" set "PY=%~dp0..\TOOL_TICH_HOP\.venv\Scripts\python.exe"
if exist "%~dp0..\..\TOOL_TICH_HOP\.venv\Scripts\python.exe" set "PY=%~dp0..\..\TOOL_TICH_HOP\.venv\Scripts\python.exe"
if exist "%~dp0.venv\Scripts\python.exe" set "PY=%~dp0.venv\Scripts\python.exe"
set "PYTHONDONTWRITEBYTECODE=1"
rem May moi: thieu thu vien thi tu tao .venv ngay trong thu muc nay (1 lan, can Internet)
"%PY%" -c "import numpy, scipy, cv2, openpyxl" >nul 2>nul
if errorlevel 1 (
    echo Lan dau chay: dang cai thu vien, cho vai phut...
    where python >nul 2>nul || (echo Chua co Python. Cai Python 3.11 tro len tai https://www.python.org/downloads/ ^(tich "Add python.exe to PATH"^) roi chay lai. & pause & exit /b 1)
    python -m venv "%~dp0.venv" && "%~dp0.venv\Scripts\python.exe" -m pip install -q -r "%~dp0requirements.txt"
    if errorlevel 1 (echo Cai thu vien khong thanh cong. Kiem tra Internet roi chay lai. & pause & exit /b 1)
    set "PY=%~dp0.venv\Scripts\python.exe"
)
set "PYTHONUTF8=1"
set /p "CHU=Nhap chu can xu ly (vi du A, hoac --het cho 34 chu): "
if "%CHU%"=="" set "CHU=A"
"%PY%" chay_tat_ca.py %CHU%
pause
