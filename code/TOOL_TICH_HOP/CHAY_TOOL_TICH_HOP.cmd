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
)

rem C31 (21/12): may moi chua co moi truong -> tu tao TOOL_TICH_HOP\.venv tu requirements.txt (1 lan, can Internet)
if not defined PY_EXE (
    echo [TOOL_TICH_HOP] Chua co moi truong Python cho tool: chay CAI_DAT_MOI_TRUONG.cmd ...
    call "%TOOL_DIR%\CAI_DAT_MOI_TRUONG.cmd" --no-pause
    if exist "%TOOL_DIR%\.venv\Scripts\python.exe" (
        set "PY_EXE=%TOOL_DIR%\.venv\Scripts\python.exe"
        set "VENV_KIND=TOOL_TICH_HOP\.venv (vua tao)"
    )
)

if not defined PY_EXE (
    echo [LOI] Chua tao duoc moi truong Python. Cai Python 3.11+ tu python.org roi bam dup CAI_DAT_MOI_TRUONG.cmd.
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
