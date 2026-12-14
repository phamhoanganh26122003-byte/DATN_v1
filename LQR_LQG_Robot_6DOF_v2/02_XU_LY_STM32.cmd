@echo off
rem Keo tha file .jsonl telemetry hoac .csv (t_us,n1..n6) vao day de phan tich va ve do thi.
rem Bam dup: chay file mau trong stm32\mau_encoder.csv.
if "%~1"=="" (
 powershell.exe -NoProfile -ExecutionPolicy Bypass -File "%~dp0sim\launch_v2.ps1" -Mode stm32
) else (
 powershell.exe -NoProfile -ExecutionPolicy Bypass -File "%~dp0sim\launch_v2.ps1" -Mode stm32 -Csv "%~1"
)
