$ErrorActionPreference = "Stop"
$webDir = Split-Path -Parent $MyInvocation.MyCommand.Path
$marker = Join-Path $webDir ".windows\environment.txt"
if (-not (Test-Path -LiteralPath $marker)) {
  throw "请先运行 .\Wit_Rebot_setup_windows.ps1"
}
$prefix = (Get-Content -LiteralPath $marker -Encoding UTF8 -Raw).Trim()
$python = Join-Path $prefix "python.exe"
if (-not (Test-Path -LiteralPath $python)) {
  throw "找不到已安装的 Python，请重新运行 .\Wit_Rebot_setup_windows.ps1"
}
$env:PATH = "$(Join-Path $prefix 'Library\bin');$(Join-Path $prefix 'Scripts');$env:PATH"

Push-Location $webDir
try {
  & $python -E -s -B -c "import app, webview; print('Motion Studio', app.APP_VERSION, app.UI_BUILD)"
  if ($LASTEXITCODE -ne 0) { throw "Web 或桌面环境不完整，请重新运行 Windows 安装脚本。" }
  & $python -E -s -m PyInstaller --version
  if ($LASTEXITCODE -ne 0) {
    throw "仅打包需要 PyInstaller。请执行 & '$python' -m pip install pyinstaller"
  }
  & $python -E -s -m PyInstaller .\packaging\Wit_Rebot_motion.spec --noconfirm --clean
  if ($LASTEXITCODE -ne 0 -or -not (Test-Path -LiteralPath ".\dist\WTZN Motion Studio.exe")) {
    throw "桌面启动器构建失败。"
  }
  Write-Host "已生成 WIT_web\dist\WTZN Motion Studio.exe。请保留完整项目和已安装环境，可创建快捷方式。"
} finally {
  Pop-Location
}
