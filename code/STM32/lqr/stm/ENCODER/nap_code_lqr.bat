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
    for /f "usebackq delims=" %%V in (`powershell -NoProfile -ExecutionPolicy Bypass -Command "$t=[System.IO.File]::ReadAllText($env:VER_HDR); if($t -match '#define\s+ROBOT_APP_VERSION_STR\s+\x22([^\x22]+)\x22'){ $Matches[1] } elseif($t -match '#define\s+ROBOT_APP_VERSION\s+(\d+)'){ $n=[int]$Matches[1]; if($n -ge 1000){ $maj=[int][math]::Floor($n/1000); 'v'+$maj+'_'+($n-1000*$maj) } else { 'v'+$n } }"` ) do set "APP_VER=%%V"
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

for %%F in ("%BIN_FILE%") do set "BIN_SIZE=%%~zF"
set /a "LAST_SEC=(BIN_SIZE - 1) / 131072"

if defined NAP_CLI_OVERRIDE (
    set "CLI_EXE=%NAP_CLI_OVERRIDE%"
) else (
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
)
if not exist "%CLI_EXE%" (
    echo [ERROR] Khong tim thay STM32_Programmer_CLI.exe!
    if "%NO_PAUSE%"=="0" pause
    exit /b 1
)

set "W32_RESCUE=-w32 0x58004800 0xAAAA -w32 0x5C001054 0x00040000 -w32 0x58004800 0x5555 -w32 0x58004804 0x6 -w32 0x58004808 0xFFF -w32 0x58004800 0xAAAA -w32 0x52002014 0x1FEF0000"
set "WIN_TIER="
set "RC=1"

echo ========================================================================
echo  NAP CUU HO DA TANG LQR-ENC-VIB %APP_VER% XUONG STM32H723ZGT6 (SWD)
echo ========================================================================
echo  CLI     : %CLI_EXE%
echo  BIN     : %BIN_FILE% (%BIN_SIZE% bytes, Sector 0..%LAST_SEC%)
echo.

echo [TANG 1/4] HOTPLUG 480 kHz + halt + dong bang/gian IWDG1 32.7s + xoa co Flash...
call "%CLI_EXE%" -c port=SWD mode=HOTPLUG freq=480 -halt %W32_RESCUE% -w "%BIN_FILE%" 0x08000000 -v -rst
set "RC=%ERRORLEVEL%"
if "%RC%"=="0" (
    set "WIN_TIER=TANG 1/4: HOTPLUG 480 kHz"
    goto :FLASH_DONE
)
echo [WARN] Tang 1/4 that bai (RC=%RC%), chuyen sang Tang 2/4...
echo.

echo [TANG 2/4] UR HWrst 480 kHz + dong bang/gian IWDG1 32.7s + xoa Sector 0..%LAST_SEC%...
call "%CLI_EXE%" -c port=SWD mode=UR reset=HWrst freq=480 %W32_RESCUE% -e [0 %LAST_SEC%] -w "%BIN_FILE%" 0x08000000 -v -rst
set "RC=%ERRORLEVEL%"
if "%RC%"=="0" (
    set "WIN_TIER=TANG 2/4: UR HWrst 480 kHz"
    goto :FLASH_DONE
)
echo [WARN] Tang 2/4 that bai (RC=%RC%), chuyen sang Tang 3/4...
echo.

echo [TANG 3/4] NORMAL SWrst 240 kHz + halt + dong bang/gian IWDG1 32.7s + xoa Sector 0..%LAST_SEC%...
call "%CLI_EXE%" -c port=SWD mode=NORMAL reset=SWrst freq=240 -halt %W32_RESCUE% -e [0 %LAST_SEC%] -w "%BIN_FILE%" 0x08000000 -v -rst
set "RC=%ERRORLEVEL%"
if "%RC%"=="0" (
    set "WIN_TIER=TANG 3/4: NORMAL SWrst 240 kHz"
    goto :FLASH_DONE
)
echo [WARN] Tang 3/4 that bai (RC=%RC%), chuyen sang Tang 4/4...
echo.

echo [TANG 4/4] CUU HO SIEU CHAM HOTPLUG 100 kHz + halt + dong bang/gian IWDG1 32.7s + xoa Sector 0..%LAST_SEC%...
call "%CLI_EXE%" -c port=SWD mode=HOTPLUG freq=100 -halt %W32_RESCUE% -e [0 %LAST_SEC%] -w "%BIN_FILE%" 0x08000000 -v -rst
set "RC=%ERRORLEVEL%"
if "%RC%"=="0" (
    set "WIN_TIER=TANG 4/4: HOTPLUG 100 kHz"
    goto :FLASH_DONE
)

:FLASH_DONE
echo.
if "%RC%"=="0" (
    echo [OK] NAP VA VERIFY THANH CONG FIRMWARE LQR-ENC-VIB %APP_VER% [%WIN_TIER%]!
) else (
    echo [FAIL] Ca 4 tang nap cuu ho deu that bai - ExitCode=%RC%. Kiem tra day ST-Link/NRST/nguon 3.3V!
)

if "%NO_PAUSE%"=="0" pause
exit /b %RC%
