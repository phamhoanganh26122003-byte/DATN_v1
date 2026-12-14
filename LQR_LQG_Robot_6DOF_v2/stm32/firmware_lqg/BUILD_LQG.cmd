@echo off
rem Bien dich firmware_lqg bang GNU Tools cua STM32CubeIDE (tu dong tim tren may). Khong nap board.
cd /d "%~dp0ENCODER"
if not exist "Core\Inc\lqg_gains.h" (
 echo Chua co Core\Inc\lqg_gains.h. Chay 01_MO_PHONG_LQG.cmd hoac 02_XU_LY_STM32.cmd mot lan de MATLAB sinh he so.
 pause
 exit /b 1
)
if not exist "Debug\makefile" copy /y "Debug\makefile.goc" "Debug\makefile" >nul
powershell.exe -NoProfile -ExecutionPolicy Bypass -File "tools\build_cmd.ps1" > "%~dp0build_log.txt" 2>&1
type "%~dp0build_log.txt"
pause
