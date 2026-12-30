# Shared environment discovery. Dot-source from project scripts; no global setup.
$script:ProjectRoot = Split-Path -Parent $PSScriptRoot
function Get-LocalToolSettings {
    $path = Join-Path $script:ProjectRoot 'tools/local.settings.json'
    if (Test-Path -LiteralPath $path) { return Get-Content -LiteralPath $path -Raw | ConvertFrom-Json }
    return [pscustomobject]@{}
}
function Get-Setting([string]$Name) {
    $settings = Get-LocalToolSettings
    if ($settings.PSObject.Properties.Name -contains $Name) { return [string]$settings.$Name }
    return ''
}
function Resolve-Program([string[]]$Candidates, [string]$Label) {
    foreach ($candidate in $Candidates) {
        if (-not $candidate) { continue }
        if (Test-Path -LiteralPath $candidate -PathType Leaf) { return (Resolve-Path -LiteralPath $candidate).Path }
        $command = Get-Command $candidate -CommandType Application -ErrorAction SilentlyContinue | Select-Object -First 1
        if ($command) { return $command.Source }
    }
    throw "$Label not found. Set tools/local.settings.json, an explicit parameter, or the ROBOT_* environment variable."
}
function Resolve-Python([string]$Explicit = '') {
    $candidates = @($Explicit, (Get-Setting 'python'), $env:ROBOT_PYTHON, 'python', 'python3',
        (Join-Path $env:USERPROFILE '.cache/codex-runtimes/codex-primary-runtime/dependencies/python/python.exe'))
    foreach ($candidate in $candidates) {
        if (-not $candidate) { continue }
        try { $program = Resolve-Program @($candidate) 'Python' } catch { continue }
        & $program -c 'import sys; assert sys.version_info >= (3, 10)' *> $null
        if ($LASTEXITCODE -eq 0) { return $program }
    }
    throw 'Python 3.10+ not found; set -Python or tools/local.settings.json python.'
}
function Resolve-HostCompiler([string]$Explicit = '') {
    return Resolve-Program @($Explicit, (Get-Setting 'compiler'), $env:ROBOT_HOST_CC, 'gcc') 'Host GCC'
}
function Resolve-Keil([string]$Explicit = '') {
    $candidates = @($Explicit, (Get-Setting 'keilPath'), $env:ROBOT_KEIL)
    foreach ($key in @('HKLM:/SOFTWARE/WOW6432Node/Keil/Products/MDK','HKLM:/SOFTWARE/Keil/Products/MDK')) {
        $installed = Get-ItemProperty -LiteralPath $key -ErrorAction SilentlyContinue
        if ($installed -and $installed.Path) { $candidates += Split-Path -Parent $installed.Path.TrimEnd('\') }
    }
    $uv = Get-Command 'UV4.exe' -CommandType Application -ErrorAction SilentlyContinue | Select-Object -First 1
    if ($uv) { $candidates += Split-Path -Parent (Split-Path -Parent $uv.Source) }
    foreach ($candidate in $candidates) {
        if (-not $candidate) { continue }
        if (Test-Path -LiteralPath $candidate -PathType Leaf) { $candidate = Split-Path -Parent (Split-Path -Parent $candidate) }
        foreach ($directory in @($candidate, (Split-Path -Parent $candidate))) {
            if ((Test-Path -LiteralPath (Join-Path $directory 'UV4/UV4.exe')) -and
                (Test-Path -LiteralPath (Join-Path $directory 'ARM/ARMCLANG/bin/armclang.exe'))) {
                return (Resolve-Path -LiteralPath $directory).Path
            }
        }
    }
    throw 'Keil5 with ARM Compiler 6 not found; set -KeilPath, ROBOT_KEIL or local.settings.json keilPath.'
}
function Get-KeilArmBin([string]$KeilPath) {
    $directory = Join-Path $KeilPath 'ARM/ARMCLANG/bin'
    foreach ($program in @('armclang.exe','armlink.exe','fromelf.exe')) {
        if (-not (Test-Path -LiteralPath (Join-Path $directory $program))) { throw "Keil tool missing: $program" }
    }
    return $directory
}
