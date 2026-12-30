param(
    [ValidateSet('Doctor','Verify','Build','Package','Release')][string]$Action = 'Verify',
    [ValidateSet('Debug','Release')][string]$Configuration = 'Debug',
    [string]$KeilPath = '', [string]$Compiler = '', [string]$Python = ''
)
$ErrorActionPreference = 'Stop'
. (Join-Path $PSScriptRoot 'common.ps1')
if ($Action -eq 'Doctor') {
    & (Join-Path $PSScriptRoot 'doctor.ps1') -KeilPath $KeilPath -Compiler $Compiler -Python $Python
    return
}
$pythonExe = Resolve-Python $Python
& $pythonExe (Join-Path $PSScriptRoot 'project_check.py') check
if ($LASTEXITCODE -ne 0) { throw 'Project integration check failed.' }
if ($Action -in @('Verify','Release')) {
    & (Join-Path $PSScriptRoot 'test.ps1') -Compiler $Compiler -Python $pythonExe
}
if ($Action -eq 'Build') {
    & (Join-Path $PSScriptRoot 'build.ps1') -Configuration $Configuration -KeilPath $KeilPath -Python $pythonExe
}
if ($Action -eq 'Release') {
    & (Join-Path $PSScriptRoot 'build.ps1') -Configuration Debug -SelfTest -KeilPath $KeilPath -Python $pythonExe
    & (Join-Path $PSScriptRoot 'build.ps1') -Configuration Release -KeilPath $KeilPath -Python $pythonExe
    & (Join-Path $PSScriptRoot 'build.ps1') -Configuration Debug -KeilPath $KeilPath -Python $pythonExe
}
if ($Action -in @('Package','Release')) {
    & $pythonExe (Join-Path $PSScriptRoot 'package.py')
    if ($LASTEXITCODE -ne 0) { throw 'Packaging failed; rebuild stale artifacts with -Action Release.' }
}
Write-Output "PASS: workflow $Action"
