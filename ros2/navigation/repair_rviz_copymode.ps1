[CmdletBinding()]
param([switch]$Full)
$ErrorActionPreference = 'Stop'
$wsl = (Get-Command wsl.exe -CommandType Application).Source
$distro = 'Ubuntu-22.04'

function Close-Navigation {
    $runners = @(Get-CimInstance Win32_Process -Filter "Name='python.exe' OR Name='pythonw.exe'" |
        Where-Object { $_.CommandLine -match 'click_nav[\\/]run_live\.py(?:["\s]|$)' })
    if ($runners.Count -eq 0) { return }
    if ($runners.Count -ne 1) { throw '有多个导航会话。请先关闭它们，再运行修复。' }
    $parent = $runners[0]
    $children = @(Get-CimInstance Win32_Process -Filter "Name='wsl.exe' AND ParentProcessId=$($parent.ProcessId)" |
        Where-Object { $_.CommandLine -match 'click_nav/run\.sh["\s]+live(?:-slam)?\s' })
    if ($children.Count -ne 1 -or $children[0].CommandLine -notmatch '/(ros_click_live_[0-9a-z_]+)(?:["\s]|$)') {
        throw '未找到正在运行的导航会话目录。请先关闭导航，再运行修复。'
    }
    $session = Join-Path ([IO.Path]::GetTempPath()) $Matches[1]
    if (-not (Test-Path -LiteralPath (Join-Path $session 'events.jsonl') -PathType Leaf)) {
        throw '导航可能仍在启动。请先关闭导航，再运行修复。'
    }
    Write-Host '正在结束当前导航会话，等待它完成停车和退出……'
    [IO.File]::WriteAllBytes((Join-Path $session 'finish'), [byte[]]@())
    $runner = Get-Process -Id $parent.ProcessId -ErrorAction SilentlyContinue
    if ($runner -and -not $runner.WaitForExit(12000)) {
        throw '导航还未退出，未重启 WSLg。请在导航窗口正常退出后重试。'
    }
    $ack = Join-Path $session 'shutdown.json'
    if (Test-Path -LiteralPath $ack) {
        $result = Get-Content -LiteralPath $ack -Raw | ConvertFrom-Json
        if ($result.disarmed -ne $true) { throw '未确认车端已停车。请先确认小车已停车，再运行修复。' }
    } elseif (Select-String -LiteralPath (Join-Path $session 'events.jsonl') -Pattern '"event"\s*:\s*"submitted"' -Quiet) {
        throw '旧会话未写出停车结果。请先确认小车已停车，再运行修复。'
    }
}

try {
    Close-Navigation
    if ($Full) {
        Write-Host '正在完全关闭 WSL（包括其他发行版和后台进程）……'
        & $wsl --shutdown
        if ($LASTEXITCODE -ne 0) { throw 'WSL 未能关闭。' }
    } else {
        Write-Host '正在重启 WSLg 图形服务；其他 WSL 后台进程会保留。'
        $old = @(& $wsl --system -- pgrep -x weston)
        if ($LASTEXITCODE -eq 0 -and $old.Count -eq 1) {
            & $wsl --system -- pkill -TERM -x weston
            if ($LASTEXITCODE -ne 0) { throw '未能停止 WSLg 图形服务。' }
        } elseif ($LASTEXITCODE -ne 1) {
            throw '无法确认当前图形服务，请在保存 WSL 中的工作后用 /full 重试。'
        }
    }

    & $wsl -d $distro --exec /bin/true
    if ($LASTEXITCODE -ne 0) { throw "无法启动 $distro。" }
    $deadline = [DateTime]::UtcNow.AddSeconds(12)
    $ready = $false
    do {
        $current = @(& $wsl --system -- pgrep -x weston)
        if ($LASTEXITCODE -eq 0 -and $current.Count -eq 1 -and ($Full -or $old -notcontains $current[0])) {
            & $wsl -d $distro --exec sh -c 'xdpyinfo >/dev/null 2>&1'
            $ready = ($LASTEXITCODE -eq 0)
        }
        if (-not $ready) { Start-Sleep -Milliseconds 300 }
    } until ($ready -or [DateTime]::UtcNow -ge $deadline)
    if (-not $ready) { throw 'WSLg 未能在等待时间内恢复。请保存 WSL 中的工作后，用 /full 重试。' }

    # Test a real Windows window: the Weston configuration flag alone does not indicate COPY MODE.
    $probe = 'WSLg-Repair-' + [Guid]::NewGuid().ToString('N').Substring(0,8)
    $testWindow = Start-Process -FilePath $wsl -ArgumentList @('-d', $distro, '--exec', 'xmessage',
        '-timeout', '6', '-center', '-title', $probe, 'WSLg-display-check') -WindowStyle Hidden -PassThru
    $limit = [DateTime]::UtcNow.AddSeconds(5)
    do {
        Start-Sleep -Milliseconds 200
        $title = Get-Process -Name msrdc -ErrorAction SilentlyContinue |
            Where-Object { $_.MainWindowTitle -like "*$probe*" } |
            Select-Object -First 1 -ExpandProperty MainWindowTitle
    } until ($title -or $testWindow.HasExited -or [DateTime]::UtcNow -ge $limit)
    if (-not $title) { throw '图形接口有响应，但没能确认测试窗口。请重新打开 RViz 验证。' }
    if ($title -match 'COPY\s*MODE') {
        throw 'WSLg 仍处于 COPY MODE。请保存 WSL 中的工作后，用 /full 重试。'
    }
    Write-Host 'WSLg 图形服务已恢复。现在可以重新打开 RViz。' -ForegroundColor Green
    exit 0
} catch {
    Write-Host $_.Exception.Message -ForegroundColor Red
    exit 1
}
