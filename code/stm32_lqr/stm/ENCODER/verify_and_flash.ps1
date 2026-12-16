# v9
param(
    [switch]$Flash
)

if ($Flash) {
    throw 'Flashing by script is disabled. Use ENCODER Debug.launch inside STM32CubeIDE.'
}

$ErrorActionPreference = "Stop"
$project = $PSScriptRoot
$codeRoot = (Resolve-Path (Join-Path $project "..\..")).Path
$pythonRoot = Join-Path $codeRoot "python"
$debugRoot = Join-Path $project "Debug"
$runtimeTemp = Join-Path $pythonRoot ".tmp"
$ideRoot = "C:\ST\STM32CubeIDE_1.19.0\STM32CubeIDE"

New-Item -ItemType Directory -Force -Path $runtimeTemp | Out-Null
$env:TEMP = $runtimeTemp.Replace("\", "/")
$env:TMP = $env:TEMP
$env:PYTHONPYCACHEPREFIX = (Join-Path $pythonRoot ".pycache").Replace("\", "/")
$env:MPLCONFIGDIR = (Join-Path $pythonRoot ".mplcache").Replace("\", "/")
$env:PYTHONDONTWRITEBYTECODE = "1"

$gnuPlugin = Get-ChildItem (Join-Path $ideRoot "plugins") -Directory |
    Where-Object { $_.Name -like "com.st.stm32cube.ide.mcu.externaltools.gnu-tools-for-stm32.*" } |
    Select-Object -First 1
$makePlugin = Get-ChildItem (Join-Path $ideRoot "plugins") -Directory |
    Where-Object { $_.Name -like "com.st.stm32cube.ide.mcu.externaltools.make.*" } |
    Select-Object -First 1
$programmerPlugin = Get-ChildItem (Join-Path $ideRoot "plugins") -Directory |
    Where-Object { $_.Name -like "com.st.stm32cube.ide.mcu.externaltools.cubeprogrammer.win32_*" } |
    Select-Object -First 1
if (-not $gnuPlugin -or -not $makePlugin -or -not $programmerPlugin) {
    throw "STM32CubeIDE GNU tools, make, or CubeProgrammer not found under $ideRoot"
}

$gnuBin = Join-Path $gnuPlugin.FullName "tools\bin"
$makeBin = Join-Path $makePlugin.FullName "tools\bin"
$make = Join-Path $makeBin "make.exe"
$programmer = Join-Path $programmerPlugin.FullName "tools\bin\STM32_Programmer_CLI.exe"
$programmerData = Join-Path $programmerPlugin.FullName "tools\Data_Base"
$programmerLoaders = Join-Path $programmerPlugin.FullName "tools\bin\FlashLoader"
$elf = Join-Path $debugRoot "ENCODER.elf"
$protocol = Get-Content (Join-Path $pythonRoot "modules\protocol.py") -Raw
$firmware = Get-Content (Join-Path $project "Core\Src\main.c") -Raw
$firstLine = (Get-Content (Join-Path $project "Core\Src\main.c") -TotalCount 1).Trim()
if ($firstLine -notmatch '^/\* v([1-9][0-9]*) \*/$') {
    throw "Invalid main.c first-line application version: $firstLine"
}
$sourceVersion = [int]$Matches[1]
& python (Join-Path $project "tools\sync_app_version.py") | Out-Null
if ($LASTEXITCODE -ne 0) { throw "Cannot generate app version header" }
$versionHeader = Get-Content (Join-Path $project "Core\Inc\robot_app_version.h") -Raw
if ($versionHeader -notmatch "#define\s+ROBOT_APP_VERSION\s+$($sourceVersion)u") {
    throw "Application version header differs from main.c"
}
if ($protocol -notmatch "FIRMWARE_VERSION\s*=\s*(\d+)") {
    throw "Cannot read Python protocol firmware version"
}
$appVersion = [int]$Matches[1]
if ($firmware -notmatch "#define\s+ROBOT_FW_VERSION\s+(\d+)u") {
    throw "Cannot read STM32 firmware version"
}
$firmwareVersion = [int]$Matches[1]
if ($appVersion -ne $firmwareVersion) {
    throw "Version mismatch: Python v$appVersion, STM32 v$firmwareVersion"
}

Write-Host "1/3: Running Python tests and host simulation..."
Push-Location $codeRoot
try {
    & python -m pytest -q python\tests\test_protocol_trajectory.py python\tests\test_c_interop.py
    if ($LASTEXITCODE -ne 0) {
        throw "Protocol/firmware tests failed; firmware will not be built or programmed."
    }
    & python -m pytest -q python\tests\test_full_cycle.py
    if ($LASTEXITCODE -ne 0) {
        throw "Full-cycle host simulation failed; firmware will not be built or programmed."
    }
    & python -m pytest -q python\tests\test_realtime.py
    if ($LASTEXITCODE -ne 0) {
        throw "GUI and offline-simulator tests failed; firmware will not be programmed."
    }
    & python -m pytest -q python\tests\test_validation.py
    if ($LASTEXITCODE -ne 0) { throw "Commissioning lock, kinematics or input regression tests failed." }
}
finally {
    Pop-Location
}

Write-Host "2/3: Building STM32 target with GNU Tools for STM32..."
$env:PATH = "$gnuBin;$makeBin;$env:PATH"
& $make -C $debugRoot -B -j2 all
if ($LASTEXITCODE -ne 0 -or -not (Test-Path $elf)) {
    throw "STM32 build failed; firmware will not be programmed."
}
if ((Get-Item $elf).LastWriteTimeUtc -lt (Get-Item (Join-Path $project "Core\Src\main.c")).LastWriteTimeUtc) {
    throw "Build output is older than main.c; refusing to program a stale image."
}
Write-Host "Build passed: $elf (application v$sourceVersion; protocol v$firmwareVersion)"

if (-not $Flash) {
    Write-Host "3/3: Preflight complete. No device was programmed. Use ENCODER Debug.launch inside STM32CubeIDE."
    exit 0
}

if (-not (Test-Path -LiteralPath $programmerData) -or -not (Test-Path -LiteralPath $programmerLoaders)) {
    throw "CubeProgrammer installation is incomplete: Data_Base or FlashLoader is missing under $programmerPlugin. Reinstall STM32CubeProgrammer/CubeIDE before -Flash; no device was programmed."
}

Write-Host "3/3: Programming application v$sourceVersion, protocol v$firmwareVersion. Confirm separately that the connected board is mechanically safe and stationary."
if ($firmware -notmatch '#define\s+ROBOT_COMMISSIONED\s+0') {
    throw "This unattended commissioning workflow only programs motion-locked firmware."
}
$evidenceRoot = Join-Path $codeRoot "evidence\2026-11-15"
New-Item -ItemType Directory -Force -Path $evidenceRoot | Out-Null
$stamp = Get-Date -Format 'yyyyMMdd_HHmmss'
$backup = Join-Path $evidenceRoot ("flash_backup_"+$stamp+".bin")
$backedUp = $false
for ($attempt=1; $attempt -le 4; $attempt++) {
    & $programmer -c port=SWD ap=0 mode=NORMAL reset=SWrst freq=1000 -u 0x08000000 0x100000 $backup -rst 2>&1 |
        Tee-Object -FilePath (Join-Path $evidenceRoot ("backup_"+$stamp+"_"+$attempt+".log"))
    if ($LASTEXITCODE -eq 0 -and (Test-Path $backup) -and (Get-Item $backup).Length -eq 0x100000) {
        $backedUp=$true; break
    }
}
if (-not $backedUp) {
    throw "Unable to back up current flash; programming was not attempted."
}
$verified = $false
for ($attempt=1; $attempt -le 4; $attempt++) {
    $attemptLog = Join-Path $evidenceRoot ("flash_"+$stamp+"_"+$attempt+".log")
    & $programmer -c port=SWD ap=0 mode=NORMAL reset=SWrst freq=1000 -w $elf -v -rst 2>&1 | Tee-Object -FilePath $attemptLog
    if ($LASTEXITCODE -eq 0 -and (Select-String -LiteralPath $attemptLog -Pattern 'Download verified successfully' -Quiet)) {
        Copy-Item -LiteralPath $attemptLog -Destination (Join-Path $evidenceRoot "flash_verified.log")
        $verified=$true; break
    }
}
if (-not $verified) {
    throw "CubeProgrammer failed or did not verify the firmware image."
}
Write-Host "CubeProgrammer reported a verified download of application v$sourceVersion, protocol v$firmwareVersion."
