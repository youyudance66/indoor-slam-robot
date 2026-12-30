[CmdletBinding(SupportsShouldProcess=$true)]
param([string]$DestinationRoot = '', [switch]$Force)
$ErrorActionPreference = 'Stop'
$projectRoot = Split-Path -Parent $PSScriptRoot
$skillName = 'stm32-robot-base'
$source = Join-Path $projectRoot "skills/$skillName"
if (-not $DestinationRoot) {
    $codexBase = if ($env:CODEX_HOME) { $env:CODEX_HOME } else { Join-Path $env:USERPROFILE '.codex' }
    $DestinationRoot = Join-Path $codexBase 'skills'
}
$root = [IO.Path]::GetFullPath($DestinationRoot)
$destination = [IO.Path]::GetFullPath((Join-Path $root $skillName))
if (-not $destination.StartsWith($root.TrimEnd('\') + '\', [StringComparison]::OrdinalIgnoreCase)) {
    throw 'Skill destination escaped installation root.'
}
if (-not (Test-Path -LiteralPath (Join-Path $source 'SKILL.md'))) { throw 'Source skill is missing.' }
$files = @(Get-ChildItem -LiteralPath $source -File -Recurse)
$changed = $false
foreach ($file in $files) {
    $relative = $file.FullName.Substring($source.Length).TrimStart('\','/')
    $target = Join-Path $destination $relative
    if (-not (Test-Path -LiteralPath $target) -or
        (Get-FileHash -LiteralPath $file.FullName).Hash -ne (Get-FileHash -LiteralPath $target).Hash) { $changed = $true }
}
if (-not $changed) { Write-Output "Skill already current: $destination"; return }
if ((Test-Path -LiteralPath $destination) -and -not $Force) {
    throw 'An existing skill differs. Use -Force to back it up and update this skill only.'
}
if ($PSCmdlet.ShouldProcess($destination, 'Install project STM32 skill')) {
    if (Test-Path -LiteralPath $destination) {
        $backupDir = Join-Path $projectRoot 'archive/skills'
        New-Item -ItemType Directory -Force -Path $backupDir | Out-Null
        $backup = Join-Path $backupDir "$skillName-$(Get-Date -Format yyyyMMdd-HHmmss-fff).zip"
        Compress-Archive -LiteralPath $destination -DestinationPath $backup
        Write-Output "Previous skill saved: $backup"
    }
    foreach ($file in $files) {
        $relative = $file.FullName.Substring($source.Length).TrimStart('\','/')
        $target = Join-Path $destination $relative
        New-Item -ItemType Directory -Force -Path (Split-Path -Parent $target) | Out-Null
        Copy-Item -LiteralPath $file.FullName -Destination $target -Force
    }
    Write-Output "Installed skill: $destination"
}
