@echo off
rem BUILD ONLY - KHONG NAP, KHONG COM
python "%~dp0ENCODER	oolsuild_integrated.py"
exit /b %errorlevel%
