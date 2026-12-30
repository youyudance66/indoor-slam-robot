param(
    [ValidateSet('Debug','Release')][string]$Configuration = 'Debug',
    [string]$KeilPath = '', [string]$Python = '', [switch]$SelfTest
)
$ErrorActionPreference = 'Stop'
. (Join-Path $PSScriptRoot 'common.ps1')
if ($SelfTest -and $Configuration -ne 'Debug') { throw '-SelfTest requires Debug.' }
$keil = Resolve-Keil $KeilPath
$pythonExe = Resolve-Python $Python
& $pythonExe (Join-Path $PSScriptRoot 'project_check.py') check
if ($LASTEXITCODE -ne 0) { throw 'Keil integration check failed.' }
$sourceHash = & $pythonExe (Join-Path $PSScriptRoot 'project_check.py') fingerprint
if ($LASTEXITCODE -ne 0) { throw 'Source fingerprint failed.' }
$sourceHash = $sourceHash.Trim()
$target = if ($SelfTest) { 'SelfTest' } else { $Configuration }
$variant = "$($Configuration.ToLower())$(if ($SelfTest) {'-selftest'})"
$mdk = Join-Path $script:ProjectRoot 'MDK-ARM'
$logDir = Join-Path $script:ProjectRoot 'build/logs'
$artifactDir = Join-Path $script:ProjectRoot 'artifacts/firmware'
$objectDir = Join-Path $mdk "Objects-$target"
$listingDir = Join-Path $mdk "Listings-$target"
New-Item -ItemType Directory -Force -Path $logDir, $artifactDir, $objectDir, $listingDir | Out-Null
$logPath = Join-Path $logDir "build-$variant.log"
# Relative arguments avoid legacy uVision command-line Unicode/path parsing.
# -r rebuilds only; no download/debug command is issued.
$arguments = @('-r','mydesign.uvprojx','-t',$target,'-o',"../build/logs/build-$variant.log",'-j0')
$process = Start-Process -FilePath (Join-Path $keil 'UV4/UV4.exe') -ArgumentList $arguments `
    -WorkingDirectory $mdk -WindowStyle Hidden -PassThru -Wait
if (-not (Test-Path -LiteralPath $logPath)) { throw "Keil did not create a build log (exit $($process.ExitCode))." }
$log = Get-Content -LiteralPath $logPath -Raw
# Raw uVision HTML can contain local license data; it is never packaged.
$log = $log -replace '(?m)^.*License Information:.*\r?\n?', ''
Set-Content -LiteralPath $logPath -Value $log -Encoding utf8
Get-Content -LiteralPath $logPath -Tail 12
$summaries = [regex]::Matches($log, '(\d+) Error\(s\),\s*(\d+) Warning\(s\)')
$last = if ($summaries.Count) { $summaries[$summaries.Count - 1] } else { $null }
if ($process.ExitCode -ne 0 -or -not $last -or $last.Groups[1].Value -ne '0' -or $last.Groups[2].Value -ne '0') {
    throw "Keil build failed or has warnings; inspect $logPath"
}
$armBin = Get-KeilArmBin $keil
$outputName = "mydesign-$($target.ToLower())"
$axfPath = Join-Path $objectDir "$outputName.axf"
$disassembly = Join-Path $listingDir 'standalone-disassembly.txt'
& (Join-Path $armBin 'fromelf.exe') --text -c "--output=$disassembly" $axfPath
if ($LASTEXITCODE -ne 0) { throw 'AXF disassembly failed.' }
if (Select-String -LiteralPath $disassembly -Quiet -Pattern '\bBKPT\s+0x0*ab\b|\bHLT\s+0x0*f000\b|\bSVC\s+0x123456\b') {
    throw 'Semihosting trap found: standalone operation is not verified.'
}
Add-Content -LiteralPath $logPath -Value 'PASS: AXF disassembly has no semihosting traps.' -Encoding utf8
$artifactName = "mydesign-$variant"
Copy-Item -LiteralPath $axfPath -Destination (Join-Path $artifactDir "$artifactName.axf") -Force
Copy-Item -LiteralPath (Join-Path $objectDir "$outputName.hex") -Destination (Join-Path $artifactDir "$artifactName.hex") -Force
& (Join-Path $armBin 'fromelf.exe') --bin "--output=$(Join-Path $artifactDir "$artifactName.bin")" $axfPath
if ($LASTEXITCODE -ne 0) { throw 'BIN conversion failed.' }
$stampArgs = @((Join-Path $PSScriptRoot 'project_check.py'), 'stamp', '--configuration', $Configuration, '--expected-source', $sourceHash)
if ($SelfTest) { $stampArgs += '--self-test' }
& $pythonExe @stampArgs
if ($LASTEXITCODE -ne 0) { throw 'Build metadata validation failed.' }
Write-Output "Firmware: $artifactDir/$artifactName.{axf,hex,bin,build.json}"
