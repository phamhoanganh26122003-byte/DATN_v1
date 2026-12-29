@echo off
setlocal EnableExtensions
chcp 65001 >nul
cd /d "%~dp0"
set "OPENBLAS_NUM_THREADS=1"
set "OMP_NUM_THREADS=1"
set "MKL_NUM_THREADS=1"
set "PYTHONDONTWRITEBYTECODE=1"
set "PYTHONUTF8=1"
rem Dung Python da co san thu vien tren may; khong co thi hoi truoc khi cai
call "%~dp0..\tim_python.cmd"
if not defined PY goto loi
echo Dang mo tool, cho vai giay...
"%PY%" app.py %*
if errorlevel 1 goto loi
exit /b 0
:loi
echo.
echo Tool dung vi loi o tren. Chup man hinh nay khi can hoi.
pause
exit /b 1
