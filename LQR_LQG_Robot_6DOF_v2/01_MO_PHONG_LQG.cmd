@echo off
rem Bam dup: mo phong chu c mac dinh (LQG 1 kHz).
rem Keo tha file Excel quy dao (1 chu hoac chuoi chu) vao day: mo phong quy dao do.
if "%~1"=="" (
 powershell.exe -NoProfile -ExecutionPolicy Bypass -File "%~dp0sim\launch_v2.ps1" -Mode chu_c
) else (
 powershell.exe -NoProfile -ExecutionPolicy Bypass -File "%~dp0sim\launch_v2.ps1" -Mode quy_dao -Csv "%~1"
)
