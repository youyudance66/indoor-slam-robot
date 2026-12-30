param([string]$KeilPath = '', [string]$Compiler = '', [string]$Python = '')
$ErrorActionPreference = 'Stop'
. (Join-Path $PSScriptRoot 'common.ps1')
$issues = 0
foreach ($role in @('Keil5', 'Python', 'Host GCC')) {
    try {
        switch ($role) {
            'Keil5' {
                $keil = Resolve-Keil $KeilPath; $value = $keil; $armBin = Get-KeilArmBin $keil
                $versionLines = @(& (Join-Path $armBin 'armclang.exe') --version)
                if ($LASTEXITCODE -ne 0) { throw 'ARM Compiler 6 version check failed.' }
                $versionLines | Select-Object -First 3
                $packs = Join-Path $keil 'ARM/PACK/Keil/STM32F1xx_DFP'
                if (-not (Test-Path -LiteralPath $packs)) { Write-Output 'INFO Device Pack: install Keil.STM32F1xx_DFP in Pack Installer if not in your user pack root.' }
            }
            'Python' { $pythonExe = Resolve-Python $Python; $value = $pythonExe }
            'Host GCC' { $value = Resolve-HostCompiler $Compiler }
        }
        Write-Output "OK   $role : $value"
    } catch { ++$issues; Write-Output "MISS $role : $_" }
}
if ($pythonExe) {
    & $pythonExe -c 'import importlib.util; print("pyserial: " + ("available" if importlib.util.find_spec("serial") else "optional, install for serial bench only: python -m pip install pyserial"))'
    & $pythonExe (Join-Path $PSScriptRoot 'project_check.py') check
    if ($LASTEXITCODE -ne 0) { ++$issues }
}
Write-Output 'No tools were installed; no board was flashed.'
if ($issues) { throw "Doctor found $issues issue(s)." }
