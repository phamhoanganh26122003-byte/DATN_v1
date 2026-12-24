@echo off
setlocal
chcp 65001 >nul
cd /d "%~dp0"
set "PY=python"
if exist "%~dp0..\TOOL_TICH_HOP\.venv\Scripts\python.exe" set "PY=%~dp0..\TOOL_TICH_HOP\.venv\Scripts\python.exe"
if exist "%~dp0..\..\TOOL_TICH_HOP\.venv\Scripts\python.exe" set "PY=%~dp0..\..\TOOL_TICH_HOP\.venv\Scripts\python.exe"
set "PYTHONDONTWRITEBYTECODE=1"
set "PYTHONUTF8=1"
set /p "CHU=Nhap chu can xu ly (vi du A, hoac --het cho 34 chu): "
if "%CHU%"=="" set "CHU=A"
"%PY%" chay_tat_ca.py %CHU%
pause
