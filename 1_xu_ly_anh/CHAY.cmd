@echo off
rem Bam dup: hien thuc don. Keo tha file video vao file nay: xu ly video do.
setlocal EnableExtensions
chcp 65001 >nul
cd /d "%~dp0"
set "PYTHONDONTWRITEBYTECODE=1"
set "PYTHONUTF8=1"
call "%~dp0..\tim_python.cmd"
if not defined PY goto het
"%PY%" chay.py %*
:het
pause
