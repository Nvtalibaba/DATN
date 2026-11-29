@echo off
:: Wrapper for E:\DATN\code\DK_robot\stm\ENCODER\build_stm32.bat (arm-none-eabi-gcc + STM32_Programmer_CLI --flash)
call "%~dp0ENCODER\build_stm32.bat" %*
exit /b %ERRORLEVEL%
