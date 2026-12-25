@echo off
setlocal
chcp 65001 >nul 2>&1

set "NO_PAUSE=0"
for %%A in (%*) do (
    if /I "%%~A"=="--no-pause" set "NO_PAUSE=1"
)

set "APP_VER=UNKNOWN"
set "VER_HDR=%~dp0Core\Inc\robot_app_version.h"
if exist "%VER_HDR%" (
    for /f "usebackq delims=" %%V in (`powershell -NoProfile -ExecutionPolicy Bypass -Command "$t=[System.IO.File]::ReadAllText($env:VER_HDR); if($t -match '#define\s+ROBOT_APP_VERSION\s+(\d+)'){ 'v'+$Matches[1] }"` ) do set "APP_VER=%%V"
)

set "BIN_FILE=%~dp0Debug\ENCODER.bin"
set "PROJ_DIR=%~dp0"
if not exist "%BIN_FILE%" (
    echo [ERROR] Khong tim thay "%BIN_FILE%"! Hay chay build_bin.bat truoc.
    if "%NO_PAUSE%"=="0" pause
    exit /b 1
)
powershell -NoProfile -ExecutionPolicy Bypass -Command "$b=Get-Item -LiteralPath $env:BIN_FILE; if($b.Length -le 0 -or $b.Length -gt 1048576){ Write-Host '[ERROR] Kich thuoc ENCODER.bin khong hop le:' $b.Length; exit 1 }; $p=$env:PROJ_DIR.TrimEnd('\'); $srcs=@(Get-ChildItem -Path (Join-Path $p 'Core'),(Join-Path $p 'Drivers') -Recurse -File -Include '*.c','*.h','*.s','*.S' -ErrorAction SilentlyContinue) + @(Get-Item -LiteralPath (Join-Path $p 'STM32H723ZGTX_FLASH.ld') -ErrorAction SilentlyContinue); $newest=($srcs | Sort-Object LastWriteTimeUtc -Descending | Select-Object -First 1); if($newest -and $b.LastWriteTimeUtc -lt $newest.LastWriteTimeUtc){ Write-Host ('[ERROR] ENCODER.bin cu hon ' + $newest.Name + '! Hay chay build_bin.bat truoc khi nap.'); exit 2 }"
if errorlevel 1 (
    if "%NO_PAUSE%"=="0" pause
    exit /b 1
)

set "CLI_EXE=C:\Program Files\STMicroelectronics\STM32Cube\STM32CubeProgrammer\bin\STM32_Programmer_CLI.exe"
if not exist "%CLI_EXE%" (
    for /f "delims=" %%P in ('where STM32_Programmer_CLI.exe 2^>nul') do set "CLI_EXE=%%P"
)
if not exist "%CLI_EXE%" (
    for /d %%D in ("C:\ST\STM32CubeIDE_*") do (
        for /d %%P in ("%%~D\STM32CubeIDE\plugins\com.st.stm32cube.ide.mcu.externaltools.cubeprogrammer.*") do (
            if exist "%%~P\tools\bin\STM32_Programmer_CLI.exe" set "CLI_EXE=%%~P\tools\bin\STM32_Programmer_CLI.exe"
        )
    )
)
if not exist "%CLI_EXE%" (
    for /d %%D in ("C:\ST\STM32CubeCLT_*") do (
        if exist "%%~D\STM32CubeProgrammer\bin\STM32_Programmer_CLI.exe" set "CLI_EXE=%%~D\STM32CubeProgrammer\bin\STM32_Programmer_CLI.exe"
    )
)
if not exist "%CLI_EXE%" (
    echo [ERROR] Khong tim thay STM32_Programmer_CLI.exe!
    if "%NO_PAUSE%"=="0" pause
    exit /b 1
)

echo ========================================================================
echo  NAP LQR-ENC-VIB %APP_VER% ENCODER.bin XUONG STM32H723ZGT6 QUA ST-LINK (SWD)
echo ========================================================================
echo  CLI : %CLI_EXE%
echo  BIN : %BIN_FILE%
echo.

"%CLI_EXE%" -c port=SWD mode=UR -w "%BIN_FILE%" 0x08000000 -v -rst
set "RC=%ERRORLEVEL%"

echo.
if "%RC%"=="0" (
    echo [OK] NAP VA VERIFY THANH CONG FIRMWARE LQR-ENC-VIB %APP_VER%!
) else (
    echo [FAIL] Nap firmware that bai - ExitCode=%RC%. Kiem tra day ST-Link/nguon 3.3V!
)

if "%NO_PAUSE%"=="0" pause
exit /b %RC%
