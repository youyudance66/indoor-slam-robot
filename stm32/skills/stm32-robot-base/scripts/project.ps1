param(
    [Parameter(Mandatory=$true)][string]$ProjectRoot,
    [ValidateSet('Doctor','Verify','Build','Package','Release')][string]$Action = 'Verify',
    [ValidateSet('Debug','Release')][string]$Configuration = 'Debug',
    [string]$KeilPath = '', [string]$Compiler = '', [string]$Python = ''
)
$ErrorActionPreference = 'Stop'
$root = (Resolve-Path -LiteralPath $ProjectRoot).Path
if (-not (Test-Path -LiteralPath (Join-Path $root 'mydesign.ioc')) -or
    -not (Test-Path -LiteralPath (Join-Path $root 'App/Src/robot_app.c'))) {
    throw 'ProjectRoot must point to the mydesign STM32 base project.'
}
& (Join-Path $root 'tools/workflow.ps1') -Action $Action -Configuration $Configuration `
    -KeilPath $KeilPath -Compiler $Compiler -Python $Python
