# v2
$ErrorActionPreference = 'Stop'
try {
    $project = Split-Path -Parent $PSScriptRoot
    $debug = Join-Path $project 'Debug'
    $elf = Join-Path $debug 'ENCODER.elf'
    $source = Join-Path $project 'Core\Src\main.c'
    $first = (Get-Content -LiteralPath $source -TotalCount 1).Trim()
    if ($first -notmatch '^/\* v([1-9][0-9]*) \*/$') { throw 'Khong doc duoc phien ban main.c' }
    $version = $Matches[1]
    $plugins = 'C:\ST\STM32CubeIDE_1.19.0\STM32CubeIDE\plugins'
    $gcc = Get-ChildItem -LiteralPath $plugins -Directory -Filter '*gnu-tools-for-stm32.13.3.rel1.win32*' | Select-Object -First 1
    $make = Get-ChildItem -LiteralPath $plugins -Directory -Filter '*externaltools.make.win32*' | Select-Object -First 1
    if (-not $gcc -or -not $make) { throw 'Khong tim thay GNU 13.3 va Make cua CubeIDE 1.19.0 tai C:\ST' }
    $env:PATH = "$(Join-Path $gcc.FullName 'tools\bin');$(Join-Path $make.FullName 'tools\bin');$env:PATH"
    & python (Join-Path $PSScriptRoot 'sync_app_version.py')
    if ($LASTEXITCODE -ne 0) { throw 'Khong dong bo duoc phien ban firmware' }
    $makefile = Get-Content -LiteralPath (Join-Path $debug 'makefile') -Raw
    $makefile = [regex]::Replace($makefile, '[A-Za-z]:[\\/][^"\r\n]*?[\\/]STM32H723ZGTX_FLASH\.ld', '../STM32H723ZGTX_FLASH.ld')
    $temporary = Join-Path $debug 'makefile.cmd-build'
    [System.IO.File]::WriteAllText($temporary, $makefile, [System.Text.UTF8Encoding]::new($false))
    & (Join-Path $make.FullName 'tools\bin\make.exe') -C $debug -f makefile.cmd-build -B -j2 all
    if ($LASTEXITCODE -ne 0 -or -not (Test-Path -LiteralPath $elf)) { throw 'Build loi; khong nap ELF cu' }
    $hash = (Get-FileHash -LiteralPath $elf -Algorithm SHA256).Hash
    Write-Host "`nBUILD THANH CONG - firmware v$version"
    Write-Host "File nap: $elf"
    Write-Host "SHA256: $hash"
} catch {
    Write-Host "`nLOI: $_" -ForegroundColor Red
    exit 1
} finally {
    if ($temporary -and (Test-Path -LiteralPath $temporary)) { Remove-Item -LiteralPath $temporary -Force }
}
