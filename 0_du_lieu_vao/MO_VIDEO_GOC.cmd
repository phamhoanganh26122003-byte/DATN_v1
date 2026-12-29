@echo off
rem Tim va mo thu muc co 34 video goc. Khong chep video.
setlocal EnableExtensions
chcp 65001 >nul
set "PYTHONDONTWRITEBYTECODE=1"
set "PYTHONUTF8=1"
call "%~dp0..\tim_python.cmd"
if not defined PY goto het
"%PY%" "%~dp0..\1_xu_ly_anh\chay.py" mo
:het
pause
