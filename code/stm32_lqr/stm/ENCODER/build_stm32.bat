@echo off
setlocal EnableDelayedExpansion
:: ============================================================================
:: STM32H723ZGT6 (ENCODER) Auto-Build & ST-Link Auto-Flash Script (YEU_CAU_DO_AN.md Section 12)
:: Usage:
::   build_stm32.bat           -> Compile latest main.c into Debug\ENCODER.{elf,bin,hex} (0 Errors)
::   build_stm32.bat --flash   -> Compile + Auto-flash & verify via ST-Link SWD + Hardware Reset
:: ============================================================================

set "PROJ_DIR=%~dp0"
if "%PROJ_DIR:~-1%"=="\" set "PROJ_DIR=%PROJ_DIR:~0,-1%"
set "DEBUG_DIR=%PROJ_DIR%\Debug"

set "GCC_DIR=C:\ST\STM32CubeIDE_1.19.0\STM32CubeIDE\plugins\com.st.stm32cube.ide.mcu.externaltools.gnu-tools-for-stm32.13.3.rel1.win32_1.0.0.202411081344\tools\bin"
if not exist "%GCC_DIR%\arm-none-eabi-gcc.exe" (
    for /f "delims=" %%G in ('where arm-none-eabi-gcc.exe 2^>nul') do if not defined _FOUND_GCC set "GCC_DIR=%%~dpG" & set "_FOUND_GCC=1"
)
set "MAKE_DIR=C:\ST\STM32CubeIDE_1.19.0\STM32CubeIDE\plugins\com.st.stm32cube.ide.mcu.externaltools.make.win32_2.2.0.202409170845\tools\bin"
if not exist "%MAKE_DIR%\make.exe" set "MAKE_DIR="
set "PROG_CLI=C:\Program Files\STMicroelectronics\STM32Cube\STM32CubeProgrammer\bin\STM32_Programmer_CLI.exe"
if not exist "%PROG_CLI%" (
    set "PROG_CLI=C:\ST\STM32CubeIDE_1.19.0\STM32CubeIDE\plugins\com.st.stm32cube.ide.mcu.externaltools.cubeprogrammer.win32_2.2.200.202503041107\tools\bin\STM32_Programmer_CLI.exe"
)

set "PATH=%GCC_DIR%;%MAKE_DIR%;%PATH%"

echo [1/3] Compiling Core/Src/main.c with arm-none-eabi-gcc (Cortex-M7, FPv5-D16 Hard-Float)...
pushd "%DEBUG_DIR%"
arm-none-eabi-gcc "../Core/Src/main.c" -mcpu=cortex-m7 -std=gnu11 -g3 -DDEBUG -DUSE_PWR_LDO_SUPPLY -DUSE_HAL_DRIVER -DSTM32H723xx -c -I../Core/Inc -I../Drivers/STM32H7xx_HAL_Driver/Inc -I../Drivers/STM32H7xx_HAL_Driver/Inc/Legacy -I../Drivers/CMSIS/Device/ST/STM32H7xx/Include -I../Drivers/CMSIS/Include -O2 -ffunction-sections -fdata-sections -Wall -Wextra -fstack-usage -fcyclomatic-complexity -MMD -MP -MF"Core/Src/main.d" -MT"Core/Src/main.o" --specs=nano.specs -mfpu=fpv5-d16 -mfloat-abi=hard -mthumb -o "Core/Src/main.o"
if errorlevel 1 (
    popd
    echo [ERROR] Compilation of main.c failed!
    exit /b 1
)

echo [2/3] Linking ENCODER.elf and generating ENCODER.bin / ENCODER.hex...
arm-none-eabi-gcc -o "ENCODER.elf" @"objects.list" -mcpu=cortex-m7 -T"%PROJ_DIR%\STM32H723ZGTX_FLASH.ld" --specs=nosys.specs -Wl,-Map="ENCODER.map" -Wl,--gc-sections -static --specs=nano.specs -mfpu=fpv5-d16 -mfloat-abi=hard -mthumb -Wl,--start-group -lc -lm -Wl,--end-group
if errorlevel 1 (
    popd
    echo [ERROR] Linking ENCODER.elf failed!
    exit /b 1
)

arm-none-eabi-objcopy -O binary "ENCODER.elf" "ENCODER.bin"
if errorlevel 1 (
    popd
    echo [ERROR] Generating ENCODER.bin failed!
    exit /b 1
)

arm-none-eabi-objcopy -O ihex "ENCODER.elf" "ENCODER.hex"
if errorlevel 1 (
    popd
    echo [ERROR] Generating ENCODER.hex failed!
    exit /b 1
)

arm-none-eabi-size "ENCODER.elf"
popd
echo [OK] Build succeeded: 0 Errors (Debug\ENCODER.elf, Debug\ENCODER.bin, Debug\ENCODER.hex ready).

if /I "%~1"=="--flash" (
    echo [3/3] Flashing Debug\ENCODER.bin to STM32H723ZGT6 at 0x08000000 via ST-Link SWD...
    "%PROG_CLI%" -c port=SWD mode=UR reset=HWrst -w "%DEBUG_DIR%\ENCODER.bin" 0x08000000 -v -rst
    if errorlevel 1 (
        echo [RETRY] 4-wire SWD fallback ^(mode=NORMAL reset=SWrst^)...
        "%PROG_CLI%" -c port=SWD mode=NORMAL reset=SWrst -w "%DEBUG_DIR%\ENCODER.bin" 0x08000000 -v -rst
    )
    if errorlevel 1 (
        echo [ERROR] ST-Link flashing failed^^! Verify ST-Link USB and SWD connection.
        exit /b 2
    )
    echo [OK] Firmware flashed, verified, and MCU reset successfully^^!
) else (
    echo [3/3] Build-only mode complete -- pass --flash to flash via STM32_Programmer_CLI.
)
exit /b 0
