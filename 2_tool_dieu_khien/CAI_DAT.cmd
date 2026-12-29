@echo off
setlocal EnableExtensions
chcp 65001 >nul
cd /d "%~dp0"
rem Tao moi truong Python rieng trong .venv va cai thu vien. Khong mo COM, khong nap firmware.
set "NO_PAUSE=0"
if /I "%~1"=="--no-pause" set "NO_PAUSE=1"
echo [1/4] Kiem file cua repo...
set "THIEU="
call :co "tich_hop\dung_chung\nguon_mo\trajectory.py"
call :co "tich_hop\d_lqr_lqg\he_so\physics_M2026.mat"
call :co "xu_ly_net_chu\data\chu_hoan_thien.npz"
call :co "du_lieu_chu\data\danh_muc_ky_tu.json"
call :co "..\4_stm32\firmware_stm32_khu_gon\Core\Inc\lqg_rung_khau_v461.h"
if defined THIEU goto thieu_file
echo [2/4] Tim Python 3.11 tro len...
set "GOC="
py -3 -c "import sys,tkinter;sys.exit(0 if sys.version_info>=(3,11) else 1)" >nul 2>nul
if not errorlevel 1 set "GOC=py -3"
if defined GOC goto tao
python -c "import sys,tkinter;sys.exit(0 if sys.version_info>=(3,11) else 1)" >nul 2>nul
if not errorlevel 1 set "GOC=python"
if defined GOC goto tao
echo [LOI] Khong co Python 3.11+ kem tkinter. Cai tu https://www.python.org/downloads/
echo       Khi cai nho tich "Add python.exe to PATH", roi chay lai file nay.
set "MA=3"
goto het
:tao
echo [3/4] Cai thu vien vao .venv, cho vai phut...
if not exist ".venv\Scripts\python.exe" %GOC% -m venv .venv
if not exist ".venv\Scripts\python.exe" goto loi_venv
".venv\Scripts\python.exe" -m pip install --disable-pip-version-check -q --upgrade pip
".venv\Scripts\python.exe" -m pip install --disable-pip-version-check -r requirements.txt
if errorlevel 1 goto loi_pip
echo [4/4] Tu kiem...
".venv\Scripts\python.exe" -m tich_hop.dung_chung.tu_kiem
set "MA=%ERRORLEVEL%"
if "%MA%"=="0" echo Xong. Mo tool: bam dup CHAY_TOOL.cmd
goto het
:thieu_file
echo [LOI] Thieu file cua repo. Hay giai nen lai ca file ZIP, khong tach rieng thu muc nay:
echo       https://github.com/phamhoanganh26122003-byte/DATN_v1
set "MA=2"
goto het
:loi_venv
echo [LOI] Khong tao duoc .venv trong thu muc nay. Thu giai nen vao thu muc khac, vi du D:\DATN
set "MA=4"
goto het
:loi_pip
echo [LOI] Khong tai duoc thu vien. Kiem tra Internet roi chay lai.
set "MA=5"
:het
if "%NO_PAUSE%"=="0" pause
exit /b %MA%
:co
if exist "%~1" exit /b 0
echo    thieu: "%~1"
set "THIEU=1"
exit /b 0
