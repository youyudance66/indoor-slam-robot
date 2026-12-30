# Start the navigation session outside the caller's terminal.
$ErrorActionPreference = 'Stop'
$entry = Join-Path $PSScriptRoot 'run_live.py'
if (-not (Test-Path -LiteralPath $entry -PathType Leaf)) { throw "Missing launcher: $entry" }
$existing = Get-CimInstance Win32_Process -Filter "Name='python.exe' OR Name='pythonw.exe'" |
    Where-Object { $_.CommandLine -match 'click_nav[\\/]run_live\.py' } |
    Select-Object -First 1
if ($existing) {
    Write-Output "A navigation session is already running (PID $($existing.ProcessId)). Switch to the RViz window."
    exit 0
}
$python = (Get-Command python.exe -CommandType Application | Select-Object -First 1).Source
$logDir = Join-Path ([IO.Path]::GetTempPath()) ('ros_click_launcher_' + [Guid]::NewGuid().ToString('N'))
$null = New-Item -ItemType Directory -Path $logDir
$proc = Start-Process -FilePath $python -ArgumentList @('-B', ('"{0}"' -f $entry), '--confirm-demo-image') `
    -WindowStyle Hidden -RedirectStandardOutput (Join-Path $logDir 'output.log') `
    -RedirectStandardError (Join-Path $logDir 'errors.log') -PassThru
Write-Output "Navigation starting (PID $($proc.Id)). RViz opens in its own window. Logs: $logDir"
