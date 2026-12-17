param(
  [switch]$WebOnly,
  [switch]$NoBrowser
)

$ErrorActionPreference = "Stop"
$webDir = Split-Path -Parent $MyInvocation.MyCommand.Path
$repoDir = Split-Path -Parent $webDir
$stateDir = Join-Path $webDir ".windows"
$environmentFile = Join-Path $stateDir "environment.txt"

if (-not (Test-Path $environmentFile)) {
  throw "Windows 环境尚未安装。请先运行 .\Wit_Rebot_setup_windows.ps1"
}
$environmentPrefix = (Get-Content $environmentFile -Raw).Trim()
$python = Join-Path $environmentPrefix "python.exe"
if (-not (Test-Path $python)) {
  throw "找不到 Python：$python。请重新运行 Windows 安装脚本。"
}

$env:PATH = "$(Join-Path $environmentPrefix 'Library\bin');$(Join-Path $environmentPrefix 'Scripts');$env:PATH"
$env:WTZN_WEB_ONLY = if ($WebOnly) { "1" } else { "0" }

function Test-TcpPort([int]$Port) {
  $client = New-Object System.Net.Sockets.TcpClient
  try {
    $result = $client.BeginConnect("127.0.0.1", $Port, $null, $null)
    if (-not $result.AsyncWaitHandle.WaitOne(350)) { return $false }
    $client.EndConnect($result)
    return $true
  } catch {
    return $false
  } finally {
    $client.Dispose()
  }
}

$webRunning = Test-TcpPort 8088
if ($webRunning) {
  Push-Location $webDir
  try {
    $expected = & $python -B -c "from app import APP_VERSION, UI_BUILD; print(APP_VERSION); print(UI_BUILD)"
    if ($LASTEXITCODE -ne 0) { throw "Web 应用加载失败，请检查安装。" }
    $status = Invoke-RestMethod -Uri "http://127.0.0.1:8088/api/status" -TimeoutSec 2
    if ($status.app_version -ne $expected[0] -or $status.ui_build -ne $expected[1] -or
        $status.protocol -ne "WIT_RPC/1" -or
        $status.web_only -isnot [bool] -or $status.web_only -ne $WebOnly.IsPresent -or
        $null -eq $status.connected -or $null -eq $status.motors) {
      throw "8088 端口已被旧版、其他启动模式或其他服务占用，请先关闭旧进程。"
    }
  } finally {
    Pop-Location
  }
}

if (-not $WebOnly -and -not $webRunning -and -not (Test-TcpPort 8765)) {
  # Verify only the selected binary. Ordinary Connect starts witd with the current payload.
  Push-Location $repoDir
  try {
    $check = @'
from WIT_commissioning.common import witd_launcher as launcher
if launcher.active_profile()['product'] != 'WIT_REBOT_HT_V1':
    raise SystemExit('The Windows launcher requires WIT_REBOT_HT_V1')
deployment = launcher.load_yaml(launcher.PROJECT_ROOT / 'configs/deployments/Wit_Rebot_HT_windows.yaml')
launcher.verify_witd(deployment['runtime']['executable'])
'@
    & $python -B -c $check
    if ($LASTEXITCODE -ne 0) { throw "Windows Runtime 检查失败，请重新运行安装脚本。" }
  } finally {
    Pop-Location
  }
}

if (-not $NoBrowser) {
  Start-Process "http://127.0.0.1:8088"
}

Write-Host "[WiT] Motion Studio: http://127.0.0.1:8088"
if ($webRunning) {
  Write-Host "[WiT] 已复用运行中的 Motion Studio。"
  return
}
if ($WebOnly) {
  Write-Host "[WiT] 仅网页模式，不会自动启动 witd。"
} else {
  Write-Host "[WiT] 普通连接时启动本机 witd。"
}
Write-Host "[WiT] 请先安全断开机械臂，再按 Ctrl+C 关闭 Web。"
Set-Location $webDir
& $python -m uvicorn app:app --host 127.0.0.1 --port 8088

