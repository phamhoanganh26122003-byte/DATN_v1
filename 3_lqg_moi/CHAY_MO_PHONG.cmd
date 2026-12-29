@echo off
rem Chay lai bang mo phong rung sau khi sua thong so. Khong noi robot. Can gcc: giai nen w64devkit vao goc o dia dang chua du an (vi du E:\w64devkit).
setlocal EnableExtensions
chcp 65001 >nul
cd /d "%~dp0"
set "PYTHONDONTWRITEBYTECODE=1"
set "PYTHONUTF8=1"
if exist "%~d0\w64devkit\bin\gcc.exe" set "PATH=%~d0\w64devkit\bin;%PATH%"
gcc --version >nul 2>nul
if errorlevel 1 (
  echo Chua thay gcc. Giai nen w64devkit vao %~d0\w64devkit roi chay lai.
  goto het
)
call "%~dp0..\tim_python.cmd"
if not defined PY goto het
cd /d "%~dp0code"
if "%~1"=="" ("%PY%" cham_sat_log.py) else ("%PY%" %*)
:het
pause
