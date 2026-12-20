@echo off
setlocal
chcp 65001 >nul 2>&1
set "NO_PAUSE=0"
for %%A in (%*) do (
    if /I "%%~A"=="--no-pause" set "NO_PAUSE=1"
)

set "BIN_FILE=%~dp0Debug\DOMINO_TEST.bin"
if not exist "%BIN_FILE%" (
    echo [ERROR] Khong tim thay file "%BIN_FILE%". Hay chay build_bin.bat truoc!
    if "%NO_PAUSE%"=="0" pause
    exit /b 1
)

set "CLI_EXE=C:\Program Files\STMicroelectronics\STM32Cube\STM32CubeProgrammer\bin\STM32_Programmer_CLI.exe"
if not exist "%CLI_EXE%" (
    for /f "delims=" %%P in ('where STM32_Programmer_CLI.exe 2^>nul') do set "CLI_EXE=%%P"
)
if not exist "%CLI_EXE%" (
    echo [ERROR] Khong tim thay STM32_Programmer_CLI.exe!
    if "%NO_PAUSE%"=="0" pause
    exit /b 1
)

echo ========================================================================
echo  NAP DOMINO_TEST.bin XUONG STM32H723ZGT6 QUA ST-LINK (SWD, mode=UR)
echo ========================================================================
"%CLI_EXE%" -c port=SWD mode=UR -w "%BIN_FILE%" 0x08000000 -v -rst
set "RC=%ERRORLEVEL%"
if "%RC%"=="0" (
    echo [OK] NAP VA VERIFY THANH CONG DOMINO_TEST.bin!
) else (
    echo [FAIL] NAP THAT BAI - ExitCode=%RC%. Kiem tra lai day ST-Link / nguon 5V.
)
if "%NO_PAUSE%"=="0" (
    echo.
    pause
)
exit /b %RC%
