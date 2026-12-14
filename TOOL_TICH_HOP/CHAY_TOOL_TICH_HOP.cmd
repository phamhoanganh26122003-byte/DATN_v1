@echo off
setlocal EnableExtensions
chcp 65001 >nul

set "TOOL_DIR=%~dp0"
if "%TOOL_DIR:~-1%"=="\" set "TOOL_DIR=%TOOL_DIR:~0,-1%"
for %%I in ("%TOOL_DIR%\..") do set "REPO_DIR=%%~fI"

set "OPENBLAS_NUM_THREADS=1"
set "OMP_NUM_THREADS=1"
set "MKL_NUM_THREADS=1"
set "PYTHONDONTWRITEBYTECODE=1"

set "NO_PAUSE=0"
if /I "%~1"=="--no-pause" (
    set "NO_PAUSE=1"
    shift
)

set "PY_EXE="
set "VENV_KIND="
if exist "%TOOL_DIR%\.venv\Scripts\python.exe" (
    set "PY_EXE=%TOOL_DIR%\.venv\Scripts\python.exe"
    set "VENV_KIND=TOOL_TICH_HOP\.venv"
) else if exist "E:\datn\.venv\Scripts\python.exe" (
    set "PY_EXE=E:\datn\.venv\Scripts\python.exe"
    set "VENV_KIND=E:\datn\.venv"
) else if exist "%REPO_DIR%\xu_ly_anh\GOI_THU_PHAP_V42_4_20261213\HE_THONG\CHUONG_TRINH\.venv\Scripts\python.exe" (
    set "PY_EXE=%REPO_DIR%\xu_ly_anh\GOI_THU_PHAP_V42_4_20261213\HE_THONG\CHUONG_TRINH\.venv\Scripts\python.exe"
    set "VENV_KIND=xu_ly_anh V42.4 .venv"
) else (
    where python >nul 2>nul
    if not errorlevel 1 (
        set "PY_EXE=python"
        set "VENV_KIND=PATH python"
    )
)

if not defined PY_EXE (
    echo [LOI] Khong tim thay Python phu hop ^(da tim TOOL_TICH_HOP\.venv, E:\datn\.venv, xu_ly_anh\.venv, python^).
    echo Hay cai Python 3.11+ cung numpy, scipy, matplotlib, pandas, pyserial, openpyxl, pillow, opencv-python.
    if "%NO_PAUSE%"=="0" pause
    exit /b 1
)

if not exist "%TOOL_DIR%\app.py" (
    echo [HUONG DAN] Chua tim thay file giao dien: "%TOOL_DIR%\app.py"
    echo Hay cap nhat repo hoac hoan tat hang muc A2 truoc khi mo giao dien.
    echo Co the chay mo phong/doi chung qua CLI:
    echo   "%PY_EXE%" "%TOOL_DIR%\scripts\chay_so_sanh_12_bai.py"
    if "%NO_PAUSE%"=="0" pause
    exit /b 1
)

echo [TOOL_TICH_HOP] Python: %PY_EXE% ^(%VENV_KIND%^)
echo [TOOL_TICH_HOP] Dang khoi chay "%TOOL_DIR%\app.py" ...
"%PY_EXE%" "%TOOL_DIR%\app.py" %*
set "RC=%ERRORLEVEL%"
if not "%RC%"=="0" (
    echo [TOOL_TICH_HOP] Chuong trinh thoat voi ma loi %RC%.
    if "%NO_PAUSE%"=="0" pause
)
exit /b %RC%
