$ErrorActionPreference = 'Stop'
$projectDir = Split-Path -Parent $MyInvocation.MyCommand.Path
Set-Location $projectDir

if (-not (python -m PyInstaller --version 2>$null)) {
    throw '当前 Python 环境未安装 PyInstaller。请先执行：python -m pip install pyinstaller'
}

python -m PyInstaller .\packaging\Wit_Rebot_motion.spec --noconfirm --clean
Write-Host '构建完成：dist\WTZN Motion Studio.exe'

