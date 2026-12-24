@echo off
setlocal EnableExtensions
chcp 65001 >nul
cd /d "%~dp0"
set "PYTHONDONTWRITEBYTECODE=1"
set "PYTHONUTF8=1"
set "KIEM=import numpy, scipy, cv2, openpyxl"
rem Lay Python da co san thu vien: .venv o day, .venv cua TOOL_TICH_HOP, roi Python cua may
set "PY="
call :thu "%~dp0.venv\Scripts\python.exe"
call :thu "%~dp0..\TOOL_TICH_HOP\.venv\Scripts\python.exe"
call :thu "%~dp0..\..\TOOL_TICH_HOP\.venv\Scripts\python.exe"
if not defined PY python -c "%KIEM%" >nul 2>nul
if not defined PY if not errorlevel 1 set "PY=python"
if defined PY goto chay

rem May moi: tu tao .venv ngay trong thu muc nay (1 lan, can Internet)
set "GOC="
py -3 -c "import sys;sys.exit(0 if sys.version_info>=(3,11) else 1)" >nul 2>nul
if not errorlevel 1 set "GOC=py -3"
if defined GOC goto cai
python -c "import sys;sys.exit(0 if sys.version_info>=(3,11) else 1)" >nul 2>nul
if not errorlevel 1 set "GOC=python"
if defined GOC goto cai
echo Chua co Python 3.11 tro len. Cai tai https://www.python.org/downloads/ (tich "Add python.exe to PATH") roi chay lai.
pause
exit /b 1

:cai
echo Lan dau chay: dang cai thu vien, cho vai phut...
%GOC% -m venv "%~dp0.venv"
"%~dp0.venv\Scripts\python.exe" -m pip install --disable-pip-version-check -q -r "%~dp0requirements.txt"
if errorlevel 1 (
    echo Cai thu vien khong thanh cong. Kiem tra Internet roi chay lai.
    pause
    exit /b 1
)
set "PY=%~dp0.venv\Scripts\python.exe"

:chay
set "CHU=%~1"
if not defined CHU set /p "CHU=Nhap chu can xu ly (vi du A, hoac --het cho 34 chu): "
if not defined CHU set "CHU=A"
"%PY%" chay_tat_ca.py %CHU%
pause
exit /b

:thu
if defined PY exit /b 0
if not exist "%~1" exit /b 0
"%~1" -c "%KIEM%" >nul 2>nul
if not errorlevel 1 set "PY=%~1"
exit /b 0
