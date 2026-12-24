@echo off
setlocal EnableExtensions
chcp 65001 >nul
set "TOOL_DIR=%~dp0"
if "%TOOL_DIR:~-1%"=="\" set "TOOL_DIR=%TOOL_DIR:~0,-1%"
for %%I in ("%TOOL_DIR%\..") do set "REPO_DIR=%%~fI"
set "NO_PAUSE=0"
if /I "%~1"=="--no-pause" set "NO_PAUSE=1"
rem ==== C31 (Claude 21/12/2026): tao moi truong Python RIENG cho tool trong TOOL_TICH_HOP\.venv tu requirements.txt ====
rem Chay duoc tren moi may Windows co Python 3.11+ (python.org, co tick tcl/tk) va Internet. Khong mo COM, khong nap firmware.
echo [1/4] Kiem du lieu di kem trong TOOL_TICH_HOP...
set "THIEU=0"
for %%D in ("TOOL_TICH_HOP\tich_hop\nguon_mo\trajectory.py" "TOOL_TICH_HOP\xu_ly_anh_v425\core\robot_compose.py" "TOOL_TICH_HOP\xu_ly_anh_v425\data\net_but_mau.json" "TOOL_TICH_HOP\du_lieu_chu\CHUONG_TRINH\data\danh_muc_ky_tu.json" "TOOL_TICH_HOP\du_lieu_chu\ROBOT_V2_2\tinh_quy_dao.py" "TOOL_TICH_HOP\tich_hop\lqg\he_so\physics_M2026.mat") do (
    if not exist "%REPO_DIR%\%%~D" (
        echo    [THIEU] %REPO_DIR%\%%~D
        set "THIEU=1"
    )
)
if "%THIEU%"=="1" (
    echo [LOI] Thieu file cua repo. Hay tai lai ca repo ^(Code - Download ZIP^) va giai nen het, khong tach rieng thu muc nay: https://github.com/phamhoanganh26122003-byte/DATN_v1
    if "%NO_PAUSE%"=="0" pause
    exit /b 2
)
echo [2/4] Tim Python goc (3.11+)...
set "PY_BASE="
py -3 -c "import sys,tkinter;sys.exit(0 if sys.version_info>=(3,11) else 1)" >nul 2>nul
if not errorlevel 1 set "PY_BASE=py -3"
if not defined PY_BASE (
    python -c "import sys,tkinter;sys.exit(0 if sys.version_info>=(3,11) else 1)" >nul 2>nul
    if not errorlevel 1 set "PY_BASE=python"
)
if not defined PY_BASE (
    echo [LOI] Khong co Python 3.11+ kem tkinter. Cai tu https://www.python.org/downloads/ ^(tick "Add python.exe to PATH" va "tcl/tk"^), roi chay lai.
    if "%NO_PAUSE%"=="0" pause
    exit /b 3
)
set "VPY=%TOOL_DIR%\.venv\Scripts\python.exe"
echo [3/4] Tao/cap nhat %TOOL_DIR%\.venv bang %PY_BASE% ...
if not exist "%VPY%" %PY_BASE% -m venv "%TOOL_DIR%\.venv"
if not exist "%VPY%" (
    echo [LOI] Khong tao duoc .venv
    if "%NO_PAUSE%"=="0" pause
    exit /b 4
)
"%VPY%" -m pip install --disable-pip-version-check -q --upgrade pip
"%VPY%" -m pip install --disable-pip-version-check -r "%TOOL_DIR%\requirements.txt"
if errorlevel 1 (
    echo [LOI] pip install that bai ^(kiem Internet / phien ban Python^).
    if "%NO_PAUSE%"=="0" pause
    exit /b 5
)
echo [4/4] Kiem import...
"%VPY%" -c "import numpy,scipy,matplotlib,openpyxl,PIL,cv2,serial,tkinter,sys;print('MOI TRUONG OK - Python',sys.version.split()[0])"
if errorlevel 1 (
    if "%NO_PAUSE%"=="0" pause
    exit /b 6
)
cd /d "%TOOL_DIR%"
"%VPY%" -m tich_hop.tu_kiem
echo Xong. Mo giao dien: bam dup CHAY_TOOL_TICH_HOP.cmd
if "%NO_PAUSE%"=="0" pause
exit /b 0
