@echo off
setlocal
cd /d "%~dp0"
set "PY_CMD="
where python >nul 2>&1 && set "PY_CMD=python"
if not defined PY_CMD (
 where python3 >nul 2>&1 && set "PY_CMD=python3"
)
if not defined PY_CMD (
 where py >nul 2>&1 && set "PY_CMD=py -3"
)
if not defined PY_CMD (
 echo Khong tim thay Python 3 tren PATH. Hay cai Python 3 va chay: pip install -r requirements.txt
 pause
 exit /b 1
)
%PY_CMD% controller\kiem_tra_python_v2.py
set "RC=%ERRORLEVEL%"
echo.
if "%RC%"=="0" (
 echo Kiem tra Python hoan tat. Ket qua luu trong results\python_crosscheck_R6400\
) else (
 echo Kiem tra Python that bai ^(ma loi %RC%^). Neu thieu thu vien hay chay: pip install -r requirements.txt
)
pause
exit /b %RC%
