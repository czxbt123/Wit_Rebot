param(
  [string]$CondaEnvironment = "wit-rebot-windows",
  [string]$HighTorqueSdkDir = "",
  [switch]$Fresh
)

$ErrorActionPreference = "Stop"
$webDir = Split-Path -Parent $MyInvocation.MyCommand.Path
$repoDir = Split-Path -Parent $webDir
$buildDir = Join-Path $repoDir "build\wit-rebot-ht-windows"
$stateDir = Join-Path $webDir ".windows"
$windowsSdkRevision = "24014d2c38b1ed7f96ae7b48da449602dd9f743a"

function Require-Command([string]$Name, [string]$Hint) {
  if (-not (Get-Command $Name -ErrorAction SilentlyContinue)) {
    throw "未找到 $Name。$Hint"
  }
}

function Enter-VisualStudioEnvironment {
  $vswhere = "${env:ProgramFiles(x86)}\Microsoft Visual Studio\Installer\vswhere.exe"
  if (-not (Test-Path $vswhere)) {
    throw "未找到 Visual Studio Installer。请安装 Visual Studio 2022 Build Tools，并勾选‘使用 C++ 的桌面开发’。"
  }
  $installationPath = & $vswhere -latest -products * `
    -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 `
    -property installationPath
  if (-not $installationPath) {
    throw "未找到 MSVC x64 编译工具。请在 Visual Studio Installer 中安装‘使用 C++ 的桌面开发’。"
  }
  $devCommand = Join-Path $installationPath "Common7\Tools\VsDevCmd.bat"
  cmd.exe /s /c "`"$devCommand`" -arch=x64 -host_arch=x64 >nul && set" |
    ForEach-Object {
      if ($_ -match "^([^=]+)=(.*)$") {
        [Environment]::SetEnvironmentVariable($Matches[1], $Matches[2], "Process")
      }
    }
}

Require-Command git "请先安装 Git for Windows。"
Require-Command conda "请先安装 Miniforge，并重新打开 PowerShell。"
Enter-VisualStudioEnvironment

if (-not $HighTorqueSdkDir) {
  $HighTorqueSdkDir = Join-Path $repoDir "vendor\Panthera-HT_SDK-Windows"
}
if (-not (Test-Path (Join-Path $HighTorqueSdkDir "panthera_cpp\motor_cpp\CMakeLists.txt"))) {
  New-Item -ItemType Directory -Force -Path (Split-Path -Parent $HighTorqueSdkDir) | Out-Null
  Write-Host "[WiT] 正在下载高擎 Windows SDK……"
  git clone --no-checkout --depth 1 --branch Windows `
    https://github.com/HighTorque-Robotics/Panthera-HT_SDK.git `
    $HighTorqueSdkDir
  if ($LASTEXITCODE -ne 0) { throw "Windows SDK 下载失败。" }
  if ((git -C $HighTorqueSdkDir rev-parse HEAD) -ne $windowsSdkRevision) {
    git -C $HighTorqueSdkDir fetch --depth 1 origin $windowsSdkRevision
    if ($LASTEXITCODE -ne 0) { throw "指定版本的 Windows SDK 下载失败。" }
  }
  git -C $HighTorqueSdkDir checkout --detach $windowsSdkRevision
  if ($LASTEXITCODE -ne 0) { throw "无法检出 Windows SDK $windowsSdkRevision。" }
}

$environmentList = conda env list --json | ConvertFrom-Json
$environmentPrefix = $environmentList.envs |
  Where-Object { (Split-Path -Leaf $_) -eq $CondaEnvironment } |
  Select-Object -First 1
if (-not $environmentPrefix) {
  Write-Host "[WiT] 正在创建 Python 3.11 环境 $CondaEnvironment……"
  conda create -y -n $CondaEnvironment -c conda-forge `
    python=3.11 cmake ninja yaml-cpp pinocchio ruckig
  if ($LASTEXITCODE -ne 0) { throw "创建 Conda 环境失败。" }
  $environmentList = conda env list --json | ConvertFrom-Json
  $environmentPrefix = $environmentList.envs |
    Where-Object { (Split-Path -Leaf $_) -eq $CondaEnvironment } |
    Select-Object -First 1
} else {
  Write-Host "[WiT] 正在检查 $CondaEnvironment 的 C++/Python 依赖……"
  conda install -y -n $CondaEnvironment -c conda-forge `
    python=3.11 cmake ninja yaml-cpp pinocchio ruckig
  if ($LASTEXITCODE -ne 0) { throw "更新 Conda 环境失败。" }
}
if (-not $environmentPrefix) {
  throw "无法确定 Conda 环境 $CondaEnvironment 的安装路径。"
}

$python = Join-Path $environmentPrefix "python.exe"
$cmake = Join-Path $environmentPrefix "Library\bin\cmake.exe"
if (-not (Test-Path $cmake)) {
  throw "找不到 Conda 环境内的 CMake：$cmake"
}
$env:PATH = "$(Join-Path $environmentPrefix 'Library\bin');$(Join-Path $environmentPrefix 'Scripts');$env:PATH"
& $python -m pip install --upgrade pip
if ($LASTEXITCODE -ne 0) { throw "pip 更新失败。" }
& $python -m pip install -r (Join-Path $webDir "requirements.txt")
if ($LASTEXITCODE -ne 0) { throw "Web 依赖安装失败。" }
Push-Location $webDir
try {
  & $python -B -c "import app, uvicorn, xacro, yaml, numpy, matplotlib; print('Motion Studio', app.APP_VERSION)"
  if ($LASTEXITCODE -ne 0) { throw "Web 应用加载失败。" }
  Set-Location $repoDir
  & $python -B -c "import sys; from WIT_commissioning.common.witd_launcher import active_profile; sys.exit(0 if active_profile()['product'] == 'WIT_REBOT_HT_V1' else 1)"
  if ($LASTEXITCODE -ne 0) { throw "Windows 安装脚本只支持 configs/active.yaml 选择的 HT 产品。" }
} finally {
  Pop-Location
}

if ($Fresh -and (Test-Path $buildDir)) {
  Remove-Item -Recurse -Force $buildDir
}
New-Item -ItemType Directory -Force -Path $buildDir | Out-Null

$prefixPath = Join-Path $environmentPrefix "Library"
$sdkSource = Join-Path $HighTorqueSdkDir "panthera_cpp\motor_cpp"
$cmakeArgs = @(
  "-S", $repoDir,
  "-B", $buildDir,
  "-G", "Ninja",
  "-DCMAKE_BUILD_TYPE=Release",
  "-DCMAKE_PREFIX_PATH=$prefixPath",
  "-DPython3_EXECUTABLE=$python",
  "-DWIT_BUILD_RUNTIME=ON",
  "-DWIT_BUILD_TESTS=OFF",
  "-DWIT_WITH_HIGH_TORQUE=ON",
  "-DWIT_WITH_PINOCCHIO=ON",
  "-DWIT_HIGH_TORQUE_SDK_SOURCE_DIR=$sdkSource",
  "-UWIT_*_PROFILE", "-UWIT_DEFAULT_URDF_PATH",
  "-DWIT_ACTIVE_CONFIG:FILEPATH=$repoDir/configs/active.yaml",
  "-DWIT_DEPLOYMENT_PROFILE:FILEPATH=$repoDir/configs/deployments/Wit_Rebot_HT_windows.yaml"
)

Write-Host "[WiT] 正在编译 Windows witd……"
& $cmake @cmakeArgs
if ($LASTEXITCODE -ne 0) { throw "CMake 配置失败。" }
& $cmake --build $buildDir --config Release --parallel 2
if ($LASTEXITCODE -ne 0) { throw "C++ 编译失败。" }

$witd = Join-Path $buildDir "bin\witd.exe"
if (-not (Test-Path $witd)) {
  throw "编译结束但未找到 $witd。"
}

New-Item -ItemType Directory -Force -Path $stateDir | Out-Null
Set-Content -Encoding UTF8 -Path (Join-Path $stateDir "environment.txt") `
  -Value $environmentPrefix

Write-Host ""
Write-Host "[WiT] Windows 环境安装完成。"
Write-Host "[WiT] 以后双击‘打开Wit_Rebot上位机.cmd’即可启动。"
Write-Host "[WiT] 实机首次连接前，请在设备管理器确认高擎通信板已出现 7 个 COM 接口。"
