@echo off
setlocal EnableExtensions
chcp 65001 >nul
cd /d "%~dp0"
set "OPENBLAS_NUM_THREADS=1"
set "OMP_NUM_THREADS=1"
set "MKL_NUM_THREADS=1"
set "PYTHONDONTWRITEBYTECODE=1"
set "PYTHONUTF8=1"
rem Lan dau chua co .venv thi tu cai (1 lan, can Internet)
if not exist ".venv\Scripts\python.exe" call CAI_DAT.cmd --no-pause
if not exist ".venv\Scripts\python.exe" goto chua_cai
".venv\Scripts\python.exe" -c "import numpy,scipy,matplotlib,openpyxl,PIL,cv2,serial,tkinter" >nul 2>nul
if errorlevel 1 call CAI_DAT.cmd --no-pause
echo Dang mo tool, cho vai giay...
".venv\Scripts\python.exe" app.py %*
if errorlevel 1 goto loi
exit /b 0
:chua_cai
echo.
echo Chua cai duoc moi truong. Doc dong [LOI] o tren, sua roi bam lai CHAY_TOOL.cmd
pause
exit /b 1
:loi
echo.
echo Tool dung vi loi o tren. Chup man hinh nay khi can hoi.
pause
exit /b 1
