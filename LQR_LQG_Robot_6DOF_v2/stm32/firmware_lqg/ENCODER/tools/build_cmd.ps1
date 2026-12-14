# v2 portable
$ErrorActionPreference = 'Stop'

function Find-Stm32Toolchain {
    $pluginCandidates = @()
    if ($env:STM32CUBEIDE_DIR) {
        $p1 = Join-Path $env:STM32CUBEIDE_DIR 'STM32CubeIDE\plugins'
        $p2 = Join-Path $env:STM32CUBEIDE_DIR 'plugins'
        $pluginCandidates += @($env:STM32CUBEIDE_DIR, $p1, $p2)
    }
    $drives = Get-PSDrive -PSProvider FileSystem | Where-Object { $_.Root -match '^[A-Za-z]:\\$' } | Select-Object -ExpandProperty Root
    foreach ($drv in $drives) {
        foreach ($pat in @('ST\STM32CubeIDE*\STM32CubeIDE\plugins', 'STM32CubeIDE*\STM32CubeIDE\plugins', 'Program Files\ST\STM32CubeIDE*\STM32CubeIDE\plugins')) {
            $dirs = Get-ChildItem -Path (Join-Path $drv $pat) -Directory -ErrorAction SilentlyContinue
            if ($dirs) { $pluginCandidates += $dirs.FullName }
        }
    }
    $pluginDirs = $pluginCandidates | Where-Object { $_ -and (Test-Path -LiteralPath $_ -PathType Container) } | Select-Object -Unique | Sort-Object -Descending
    foreach ($plugins in $pluginDirs) {
        $gcc = Get-ChildItem -LiteralPath $plugins -Directory -Filter '*gnu-tools-for-stm32*' -ErrorAction SilentlyContinue | Sort-Object Name -Descending | Select-Object -First 1
        $make = Get-ChildItem -LiteralPath $plugins -Directory -Filter '*externaltools.make*' -ErrorAction SilentlyContinue | Sort-Object Name -Descending | Select-Object -First 1
        if ($gcc -and $make) {
            return @{
                GccBin  = Join-Path $gcc.FullName 'tools\bin'
                MakeExe = Join-Path $make.FullName 'tools\bin\make.exe'
                MakeBin = Join-Path $make.FullName 'tools\bin'
            }
        }
    }
    $gccPath = Get-Command arm-none-eabi-gcc -ErrorAction SilentlyContinue | Select-Object -First 1
    $makePath = Get-Command make -ErrorAction SilentlyContinue | Select-Object -First 1
    if ($gccPath -and $makePath) {
        return @{
            GccBin  = Split-Path -Parent $gccPath.Source
            MakeExe = $makePath.Source
            MakeBin = Split-Path -Parent $makePath.Source
        }
    }
    throw 'Khong tim thay STM32CubeIDE hoac arm-none-eabi-gcc + make. Hay cai STM32CubeIDE hoac dat bien moi truong STM32CUBEIDE_DIR.'
}

function Invoke-SyncAppVersion([string]$scriptPath) {
    $pyCmd = $null
    foreach ($name in @('python', 'python3', 'py')) {
        $c = Get-Command $name -ErrorAction SilentlyContinue | Select-Object -First 1
        if ($c) { $pyCmd = $c.Name; break }
    }
    if (-not $pyCmd) { throw 'Khong tim thay Python (python / python3 / py) de dong bo phien ban firmware.' }
    if ($pyCmd -eq 'py') { & py -3 $scriptPath } else { & $pyCmd $scriptPath }
    if ($LASTEXITCODE -ne 0) { throw 'Khong dong bo duoc phien ban firmware' }
}

$temporary = $null
try {
    $project = Split-Path -Parent $PSScriptRoot
    $debug = Join-Path $project 'Debug'
    $elf = Join-Path $debug 'ENCODER.elf'
    $source = Join-Path $project 'Core\Src\main.c'
    $first = (Get-Content -LiteralPath $source -TotalCount 1).Trim()
    if ($first -notmatch '^/\* v([1-9][0-9]*) \*/$') { throw 'Khong doc duoc phien ban main.c' }
    $version = $Matches[1]

    $tc = Find-Stm32Toolchain
    $env:PATH = "$($tc.GccBin);$($tc.MakeBin);$env:PATH"
    Invoke-SyncAppVersion (Join-Path $PSScriptRoot 'sync_app_version.py')

    $makefile = Get-Content -LiteralPath (Join-Path $debug 'makefile') -Raw
    $makefile = [regex]::Replace($makefile, '[A-Za-z]:[\\/][^"\r\n]*?[\\/]STM32H723ZGTX_FLASH\.ld', '../STM32H723ZGTX_FLASH.ld')
    $temporary = Join-Path $debug 'makefile.cmd-build'
    [System.IO.File]::WriteAllText($temporary, $makefile, [System.Text.UTF8Encoding]::new($false))
    & $tc.MakeExe -C $debug -f makefile.cmd-build -B -j2 APP_VERSION_SYNC=OK all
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
