@echo off
:: Wrapper for E:\DATN\code\STM32\stm\ENCODER\build_stm32.bat (build-only default; pass --flash to run STM32_Programmer_CLI --flash)
call "%~dp0ENCODER\build_stm32.bat" %*
exit /b %ERRORLEVEL%
