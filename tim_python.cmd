@echo off
rem Tim Python da co du thu vien, khong cai them gi. Ket qua nam trong bien PY.
set "PY="
set "_G=%~dp0"
set "_K=import numpy,scipy,matplotlib,openpyxl,PIL,cv2,serial,tkinter"
call :thu "%_G%2_tool_dieu_khien\.venv\Scripts\python.exe"
call :thu "%_G%..\DATN_v1\code\TOOL_TICH_HOP\.venv\Scripts\python.exe"
call :thu "%_G%..\DATN_v1\2_tool_dieu_khien\.venv\Scripts\python.exe"
call :thu "%USERPROFILE%\Documents\GitHub\DATN_v1\2_tool_dieu_khien\.venv\Scripts\python.exe"
if defined PY exit /b 0
python -c "%_K%" >nul 2>nul
if not errorlevel 1 set "PY=python"
if defined PY exit /b 0
echo Chua thay Python co du thu vien tren may nay.
echo Neu dong y, chuong trinh se tai va cai vao 2_tool_dieu_khien\.venv, chiem khoang 500 MB.
set "_TL="
set /p "_TL=Go C roi nhan Enter de cai, hoac chi nhan Enter de thoi: "
if /I not "%_TL%"=="C" exit /b 1
call "%_G%2_tool_dieu_khien\CAI_DAT.cmd" --no-pause
call :thu "%_G%2_tool_dieu_khien\.venv\Scripts\python.exe"
if defined PY exit /b 0
exit /b 1
:thu
if defined PY exit /b 0
if not exist "%~1" exit /b 0
"%~1" -c "%_K%" >nul 2>nul
if not errorlevel 1 set "PY=%~1"
exit /b 0
