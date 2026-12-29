@echo off
rem Kiem ca thu muc theo dung thu tu xu ly. Khong mo COM, khong nap firmware, khong noi robot.
rem KIEM_TRA.cmd        kiem nhanh 6 chu
rem KIEM_TRA.cmd --het  ca 34 chu va dau
setlocal EnableExtensions
chcp 65001 >nul
cd /d "%~dp0"
set "PYTHONDONTWRITEBYTECODE=1"
set "PYTHONUTF8=1"
call "%~dp0tim_python.cmd"
if not defined PY goto het
"%PY%" kiem_tra.py %*
:het
pause
