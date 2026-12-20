@echo off
setlocal
chcp 65001 >nul 2>&1
set "NO_PAUSE=0"
set "DO_CLEAN=0"
for %%A in (%*) do (
    if /I "%%~A"=="--no-pause" set "NO_PAUSE=1"
    if /I "%%~A"=="--clean" set "DO_CLEAN=1"
)
powershell -NoProfile -ExecutionPolicy Bypass -Command "$raw = [System.IO.File]::ReadAllText('%~f0', [System.Text.Encoding]::UTF8); $idx = $raw.LastIndexOf('#___PS_BEGIN___'); $code = $raw.Substring($idx); & ([ScriptBlock]::Create($code)) '%~dp0' '%DO_CLEAN%'"
set "RC=%ERRORLEVEL%"
if "%NO_PAUSE%"=="0" (
    echo.
    pause
)
exit /b %RC%
#___PS_BEGIN___
param([string]$ProjDir, [string]$DoCleanFlag)

$ErrorActionPreference = 'Stop'
$swTotal = [System.Diagnostics.Stopwatch]::StartNew()
$ProjDir = $ProjDir.TrimEnd('\')
$DebugDir = Join-Path $ProjDir 'Debug'
$DoClean = ($DoCleanFlag -eq '1')

function Write-Banner($Text, $Color) {
    Write-Host "========================================================================" -ForegroundColor $Color
    Write-Host " $Text" -ForegroundColor $Color
    Write-Host "========================================================================" -ForegroundColor $Color
}

function Find-ArmGccBinDir {
    $cmd = Get-Command 'arm-none-eabi-gcc.exe' -ErrorAction SilentlyContinue
    if ($cmd -and (Test-Path $cmd.Source)) {
        return (Split-Path -Parent $cmd.Source)
    }
    $searchRoots = @(
        'C:\ST',
        'C:\Program Files\STMicroelectronics',
        'C:\Program Files\ST',
        'C:\Program Files (x86)\Arm GNU Toolchain',
        'C:\Program Files\Arm GNU Toolchain',
        "$env:LOCALAPPDATA\Programs"
    )
    $found = @()
    foreach ($root in $searchRoots) {
        if (Test-Path $root) {
            $hits = Get-ChildItem -Path $root -Filter 'arm-none-eabi-gcc.exe' -Recurse -ErrorAction SilentlyContinue
            if ($hits) { $found += $hits }
        }
    }
    if ($found.Count -gt 0) {
        $best = $found | Sort-Object FullName -Descending | Select-Object -First 1
        return (Split-Path -Parent $best.FullName)
    }
    return $null
}

function Get-HeaderDepsFromDFile([string]$DFile, [string]$BaseDir) {
    $deps = @()
    if (-not (Test-Path $DFile)) { return $deps }
    try {
        $txt = [System.IO.File]::ReadAllText($DFile) -replace "\\\r?\n", " "
        $colon = $txt.IndexOf(':')
        if ($colon -lt 0) { return $deps }
        $rhs = $txt.Substring($colon + 1)
        foreach ($tok in ($rhs -split '\s+')) {
            if ([string]::IsNullOrWhiteSpace($tok)) { continue }
            $p = $tok.Trim('"')
            if (-not [System.IO.Path]::IsPathRooted($p)) {
                $p = [System.IO.Path]::GetFullPath((Join-Path $BaseDir $p))
            }
            if (Test-Path $p) { $deps += $p }
        }
    } catch {}
    return $deps
}

try {
    $appVer = 'v1.0 (DOMINO_TEST)'
    $mainH = Join-Path $ProjDir 'Core\Inc\main.h'
    if (Test-Path $mainH) {
        $mTxt = [System.IO.File]::ReadAllText($mainH)
        if ($mTxt -match '#define\s+DOMINO_FW_VERSION_STR\s+"([^"]+)"') {
            $appVer = "$($Matches[1]) (DOMINO_TEST)"
        }
    }

    Write-Banner "STM32H723ZGT6 STANDALONE BUILD (.BIN) | DOMINO_TEST $appVer" 'Cyan'

    # 2. Locate toolchain
    $gccBin = Find-ArmGccBinDir
    if (-not $gccBin) {
        throw "Khong tim thay arm-none-eabi-gcc.exe (hay cai STM32CubeCLT / Arm GNU Toolchain hoac them vao PATH)."
    }
    $gccExe = Join-Path $gccBin 'arm-none-eabi-gcc.exe'
    $objcopyExe = Join-Path $gccBin 'arm-none-eabi-objcopy.exe'
    $sizeExe = Join-Path $gccBin 'arm-none-eabi-size.exe'
    Write-Host "[TOOLCHAIN] $gccBin" -ForegroundColor Gray

    $ldScript = Join-Path $ProjDir 'STM32H723ZGTX_FLASH.ld'
    if (-not (Test-Path $ldScript)) {
        throw "Khong tim thay linker script: $ldScript"
    }

    if (-not (Test-Path $DebugDir)) {
        New-Item -ItemType Directory -Path $DebugDir -Force | Out-Null
    }

    # 3. Clean if requested
    if ($DoClean) {
        Write-Host "[CLEAN] Xoa cac file .o/.d/.su/.cyclo va DOMINO_TEST.{elf,bin,hex,map} trong Debug\..." -ForegroundColor Yellow
        foreach ($sub in @('Core', 'Drivers')) {
            $pSub = Join-Path $DebugDir $sub
            if (Test-Path $pSub) {
                Get-ChildItem -Path $pSub -Recurse -File -Include '*.o','*.d','*.su','*.cyclo' -ErrorAction SilentlyContinue | Remove-Item -Force -ErrorAction SilentlyContinue
            }
        }
        foreach ($art in @('DOMINO_TEST.elf','DOMINO_TEST.bin','DOMINO_TEST.hex','DOMINO_TEST.map','objects.list')) {
            $pArt = Join-Path $DebugDir $art
            if (Test-Path $pArt) { Remove-Item -Path $pArt -Force -ErrorAction SilentlyContinue }
        }
    }

    # 4. Auto-scan all .c, .s, .S sources in Core/ and Drivers/
    $scanDirs = @((Join-Path $ProjDir 'Core'), (Join-Path $ProjDir 'Drivers')) | Where-Object { Test-Path $_ }
    $srcFiles = Get-ChildItem -Path $scanDirs -Recurse -File -Include '*.c','*.s','*.S' |
        Where-Object { $_.Name -notlike '*_template.c' } |
        Sort-Object FullName

    if ($srcFiles.Count -eq 0) {
        throw "Khong tim thay file nguon .c/.s nao trong Core/ va Drivers/."
    }

    # Collect exact include paths from Debug/makefile + any extra header folders inside Core/
    $incPaths = [System.Collections.Generic.List[string]]::new()
    $stdIncs = @(
        'Core\Inc',
        'Drivers\STM32H7xx_HAL_Driver\Inc',
        'Drivers\STM32H7xx_HAL_Driver\Inc\Legacy',
        'Drivers\CMSIS\Device\ST\STM32H7xx\Include',
        'Drivers\CMSIS\Include'
    )
    foreach ($relInc in $stdIncs) {
        $fullInc = Join-Path $ProjDir $relInc
        if ((Test-Path $fullInc) -and -not $incPaths.Contains($fullInc)) {
            $incPaths.Add($fullInc)
        }
    }
    $coreDir = Join-Path $ProjDir 'Core'
    if (Test-Path $coreDir) {
        Get-ChildItem -Path $coreDir -Recurse -File -Filter '*.h' | ForEach-Object {
            $d = $_.DirectoryName
            if (-not $incPaths.Contains($d)) { $incPaths.Add($d) }
        }
    }
    $incFlags = ($incPaths | ForEach-Object { "-I`"$_`"" }) -join ' '

    # 5. Prepare compile jobs (incremental check)
    $jobs = @()
    $objRelList = [System.Collections.Generic.List[string]]::new()
    $skippedCount = 0

    foreach ($sf in $srcFiles) {
        $rel = $sf.FullName.Substring($ProjDir.Length + 1)
        $relNoExt = [System.IO.Path]::ChangeExtension($rel, $null).TrimEnd('.')
        $objPath = Join-Path $DebugDir ($relNoExt + '.o')
        $depPath = Join-Path $DebugDir ($relNoExt + '.d')
        $objDir = Split-Path -Parent $objPath
        if (-not (Test-Path $objDir)) {
            New-Item -ItemType Directory -Path $objDir -Force | Out-Null
        }
        $objRelPosix = './' + ($relNoExt -replace '\\', '/') + '.o'
        $objRelList.Add($objRelPosix)

        $needCompile = $DoClean -or (-not (Test-Path $objPath))
        if (-not $needCompile) {
            $objTime = (Get-Item $objPath).LastWriteTimeUtc
            if ($sf.LastWriteTimeUtc -gt $objTime) {
                $needCompile = $true
            } elseif (Test-Path $depPath) {
                foreach ($hd in (Get-HeaderDepsFromDFile $depPath $DebugDir)) {
                    if ((Get-Item $hd).LastWriteTimeUtc -gt $objTime) {
                        $needCompile = $true
                        break
                    }
                }
            }
        }

        if ($needCompile) {
            $isAsm = ($sf.Extension -ieq '.s')
            if ($isAsm) {
                $argsStr = "-mcpu=cortex-m7 -g3 -DDEBUG -c -x assembler-with-cpp -MMD -MP -MF`"$depPath`" -MT`"$objRelPosix`" --specs=nano.specs -mfpu=fpv5-d16 -mfloat-abi=hard -mthumb -o `"$objPath`" `"$($sf.FullName)`""
            } else {
                $argsStr = "`"$($sf.FullName)`" -mcpu=cortex-m7 -std=gnu11 -g3 -DDEBUG -DUSE_PWR_LDO_SUPPLY -DUSE_HAL_DRIVER -DSTM32H723xx -c $incFlags -O2 -ffunction-sections -fdata-sections -Wall -fstack-usage -fcyclomatic-complexity -MMD -MP -MF`"$depPath`" -MT`"$objRelPosix`" --specs=nano.specs -mfpu=fpv5-d16 -mfloat-abi=hard -mthumb -o `"$objPath`""
            }
            $jobs += [PSCustomObject]@{ Rel = $rel; Args = $argsStr }
        } else {
            $skippedCount++
        }
    }

    $threads = [Math]::Min(16, [Math]::Max(2, [Environment]::ProcessorCount))
    Write-Host "[1/3] Quet duoc $($srcFiles.Count) file nguon (.c/.s) | Can bien dich: $($jobs.Count) | Da cap nhat: $skippedCount | Luong: $threads" -ForegroundColor Cyan

    # 6. Parallel compile
    if ($jobs.Count -gt 0) {
        $pool = [RunspaceFactory]::CreateRunspacePool(1, $threads)
        $pool.Open()
        $workerScript = {
            param($GccExe, $WorkDir, $Rel, $ArgsStr)
            $psi = [System.Diagnostics.ProcessStartInfo]::new()
            $psi.FileName = $GccExe
            $psi.Arguments = $ArgsStr
            $psi.WorkingDirectory = $WorkDir
            $psi.UseShellExecute = $false
            $psi.RedirectStandardOutput = $true
            $psi.RedirectStandardError = $true
            $psi.CreateNoWindow = $true
            $p = [System.Diagnostics.Process]::Start($psi)
            $stdout = $p.StandardOutput.ReadToEnd()
            $stderr = $p.StandardError.ReadToEnd()
            $p.WaitForExit()
            [PSCustomObject]@{
                Rel = $Rel
                ExitCode = $p.ExitCode
                StdOut = $stdout
                StdErr = $stderr
            }
        }
        $asyncHandles = @()
        foreach ($j in $jobs) {
            $ps = [PowerShell]::Create()
            $ps.RunspacePool = $pool
            [void]$ps.AddScript($workerScript).AddArgument($gccExe).AddArgument($DebugDir).AddArgument($j.Rel).AddArgument($j.Args)
            $asyncHandles += [PSCustomObject]@{ PS = $ps; Handle = $ps.BeginInvoke(); Rel = $j.Rel }
        }

        $failed = @()
        $doneCnt = 0
        foreach ($h in $asyncHandles) {
            $res = $h.PS.EndInvoke($h.Handle) | Select-Object -First 1
            $h.PS.Dispose()
            $doneCnt++
            if ($res.ExitCode -ne 0) {
                $failed += $res
                Write-Host "  [FAIL] $($res.Rel)" -ForegroundColor Red
                if ($res.StdOut) { Write-Host $res.StdOut -ForegroundColor Red }
                if ($res.StdErr) { Write-Host $res.StdErr -ForegroundColor Red }
            } else {
                if ($res.StdErr) {
                    Write-Host "  [WARN] $($res.Rel)" -ForegroundColor Yellow
                    Write-Host $res.StdErr.TrimEnd() -ForegroundColor DarkYellow
                } else {
                    Write-Host ("  [{0,2}/{1}] OK: {2}" -f $doneCnt, $jobs.Count, $res.Rel) -ForegroundColor DarkGray
                }
            }
        }
        $pool.Close()
        $pool.Dispose()
        if ($failed.Count -gt 0) {
            throw "Bien dich that bai $($failed.Count) file! Xem chi tiet loi phia tren."
        }
    }

    # 7. Write objects.list and link ENCODER.elf
    $objListFile = Join-Path $DebugDir 'objects.list'
    $objListContent = ($objRelList | ForEach-Object { "`"$_`"" }) -join "`n"
    [System.IO.File]::WriteAllText($objListFile, $objListContent + "`n", [System.Text.UTF8Encoding]::new($false))

    Write-Host "[2/3] Lien ket DOMINO_TEST.elf va xuat DOMINO_TEST.bin / DOMINO_TEST.hex..." -ForegroundColor Cyan
    Push-Location $DebugDir
    try {
        & $gccExe -o 'DOMINO_TEST.elf' '@objects.list' -mcpu=cortex-m7 "-T$ldScript" '--specs=nosys.specs' '-Wl,-Map=DOMINO_TEST.map' '-Wl,--gc-sections' -static '--specs=nano.specs' -mfpu=fpv5-d16 -mfloat-abi=hard -mthumb '-Wl,--start-group' -lc -lm '-Wl,--end-group'
        if ($LASTEXITCODE -ne 0) { throw "Lien ket DOMINO_TEST.elf that bai (ExitCode=$LASTEXITCODE)." }

        & $objcopyExe -O binary 'DOMINO_TEST.elf' 'DOMINO_TEST.bin'
        if ($LASTEXITCODE -ne 0) { throw "Xuat DOMINO_TEST.bin that bai (ExitCode=$LASTEXITCODE)." }

        & $objcopyExe -O ihex 'DOMINO_TEST.elf' 'DOMINO_TEST.hex'
        if ($LASTEXITCODE -ne 0) { throw "Xuat DOMINO_TEST.hex that bai (ExitCode=$LASTEXITCODE)." }

        Write-Host "[3/3] Thong ke Flash / RAM (arm-none-eabi-size):" -ForegroundColor Cyan
        $sizeLines = & $sizeExe 'DOMINO_TEST.elf'
        $sizeLines | ForEach-Object { Write-Host "  $_" -ForegroundColor White }
        if ($sizeLines.Count -ge 2) {
            $cols = ($sizeLines[1].Trim() -split '\s+')
            if ($cols.Count -ge 3) {
                $flashBytes = [int]$cols[0] + [int]$cols[1]
                $ramBytes = [int]$cols[1] + [int]$cols[2]
                Write-Host ("  => Flash (text+data): {0:N0} bytes ({1:N2} KB) | RAM (data+bss): {2:N0} bytes ({3:N2} KB)" -f $flashBytes, ($flashBytes / 1024.0), $ramBytes, ($ramBytes / 1024.0)) -ForegroundColor Green
            }
        }
    } finally {
        Pop-Location
    }

    $binPath = Join-Path $DebugDir 'DOMINO_TEST.bin'
    $hexPath = Join-Path $DebugDir 'DOMINO_TEST.hex'
    $elfPath = Join-Path $DebugDir 'DOMINO_TEST.elf'
    $binSize = (Get-Item $binPath).Length
    $hexSize = (Get-Item $hexPath).Length
    $elfSize = (Get-Item $elfPath).Length
    $swTotal.Stop()

    Write-Banner ("BUILD THANH CONG (0 ERRORS) | {0} | {1:N2}s | {2} file nguon" -f $appVer, $swTotal.Elapsed.TotalSeconds, $srcFiles.Count) 'Green'
    Write-Host ("  BIN : {0} ({1:N0} bytes)" -f $binPath, $binSize) -ForegroundColor Green
    Write-Host ("  HEX : {0} ({1:N0} bytes)" -f $hexPath, $hexSize) -ForegroundColor Green
    Write-Host ("  ELF : {0} ({1:N0} bytes)" -f $elfPath, $elfSize) -ForegroundColor Green
    exit 0
} catch {
    $swTotal.Stop()
    Write-Banner ("BUILD THAT BAI ({0:N2}s)" -f $swTotal.Elapsed.TotalSeconds) 'Red'
    Write-Host "  [ERROR] $($_.Exception.Message)" -ForegroundColor Red
    exit 1
}
