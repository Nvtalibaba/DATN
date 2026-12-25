@echo off
rem Wrapper delegating to nap_code_lqr.bat (SWD mode=UR, --no-pause supported) for LQR-ENC-VIB v524
call "%~dp0nap_code_lqr.bat" %*
exit /b %ERRORLEVEL%
