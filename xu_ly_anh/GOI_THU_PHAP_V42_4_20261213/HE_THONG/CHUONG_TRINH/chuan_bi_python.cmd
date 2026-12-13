@echo off
rem Chuan bi Python rieng cho goi V42.4 (tu tao .venv lan dau, tu cai thu vien can thiet).
set "OPENBLAS_NUM_THREADS=1"
set "OMP_NUM_THREADS=1"
set "PYTHONDONTWRITEBYTECODE=1"
set "PYTHONIOENCODING=utf-8"
set "VENV=%~dp0.venv"
set "PY=%VENV%\Scripts\python.exe"
if exist "%PY%" goto kiem_tra
set "BASE="
where py >nul 2>nul && set "BASE=py -3"
if not defined BASE where python >nul 2>nul && set "BASE=python"
if not defined BASE (
  echo Chua co Python tren may. Hay cai Python 3.11 tro len tu https://www.python.org/downloads/
  echo Khi cai nho tick "Add python.exe to PATH", sau do bam lai MO_TOOL_TAO_QUY_DAO.cmd.
  exit /b 1
)
echo Lan dau chay tren may nay: dang tao moi truong Python rieng cho goi...
%BASE% -m venv "%VENV%"
if errorlevel 1 exit /b 1
:kiem_tra
"%PY%" -B -c "import numpy, scipy, cv2, matplotlib, PIL, openpyxl, tkinter" 2>nul
if not errorlevel 1 goto xong
echo Dang cai thu vien Python (can Internet, chi lam 1 lan, mat vai phut)...
"%PY%" -m pip install --upgrade pip
"%PY%" -m pip install -r "%~dp0requirements.txt"
if errorlevel 1 exit /b 1
:xong
exit /b 0
