@echo off
rem Bam dup: mo phong va so sanh chu c mac dinh (Co LQG vs Khong bu).
rem Keo tha file Excel/CSV quy dao (1 chu hoac chuoi chu) vao day: so sanh quy dao do.
set "V2_SO_SANH=1"
if "%~1"=="" (
 powershell.exe -NoProfile -ExecutionPolicy Bypass -File "%~dp0sim\launch_v2.ps1" -Mode chu_c
) else (
 powershell.exe -NoProfile -ExecutionPolicy Bypass -File "%~dp0sim\launch_v2.ps1" -Mode quy_dao -Csv "%~1"
)
