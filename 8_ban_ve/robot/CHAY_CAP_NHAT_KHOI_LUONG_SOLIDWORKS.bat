@echo off
chcp 65001 >nul
echo ========================================================================
echo   CAP NHAT KHOI LUONG TU EXCEL VAO SOLIDWORKS 2025
echo ========================================================================
echo.
set "SCRIPT_DIR=%~dp0cap_nhat_khoi_luong_solidworks"
"E:\datn\.venv\Scripts\python.exe" "%SCRIPT_DIR%\export_excel_mass_manifest.py"
if errorlevel 1 (
    echo [LOI] Khong doc duoc Bang_Can_Khoi_Luong_Chi_Tiet_Robot.xlsx!
    pause
    exit /b 1
)
echo.
"%SCRIPT_DIR%\apply_mass_to_solidworks.exe"
set "EC=%ERRORLEVEL%"
echo.
if "%EC%"=="0" (
    echo [THANH CONG] Da cap nhat va luu khoi luong vao toan bo file SolidWorks.
) else (
    echo [CANH BAO] Co loi trong qua trinh cap nhat (ma loi %EC%). Xem solidworks_mass_update_report.csv.
)
pause
exit /b %EC%
