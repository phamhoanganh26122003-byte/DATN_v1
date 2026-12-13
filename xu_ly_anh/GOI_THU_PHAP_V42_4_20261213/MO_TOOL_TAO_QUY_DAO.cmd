@echo off
rem MO TOOL TAO QUY DAO & MO PHONG THU PHAP V42.4 - bam dup chuot vao file nay
chcp 65001 >nul
setlocal
set "OPENBLAS_NUM_THREADS=1"
set "OMP_NUM_THREADS=1"
set "PYTHONDONTWRITEBYTECODE=1"
set "PYTHONIOENCODING=utf-8"
call "%~dp0HE_THONG\CHUONG_TRINH\chuan_bi_python.cmd"
if errorlevel 1 (
  echo Khong chuan bi duoc Python - xem thong bao o tren.
  pause
  exit /b 1
)
cd /d "%~dp0HE_THONG\CHUONG_TRINH"
"%PY%" -B tool.py %*
if errorlevel 1 (
  echo.
  echo Tool bao loi - xem dong loi o tren.
  pause
)
