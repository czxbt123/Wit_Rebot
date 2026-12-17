# WTZN Motion Studio · Wit_Rebot_HT

普通连接使用本机 C++ `witd` 的 `WIT_RPC/1` 接口。需要 MoveIt 或 ROS 2 工作流时再选择 ROS 2 连接。
两种连接互斥，只有 `witd` 打开硬件。上位机提供模型、关节和 TCP 控制、示教、记录与诊断。

[快速入门](../docs/WIT_REBOT_HT_GETTING_STARTED_ZH.md) · [配件配置](../docs/WIT_REBOT_HT_ACCESSORIES_ZH.md) · [修改记录](CHANGELOG.md)

## Ubuntu 22.04

在完整项目根目录运行以下命令。首次安装包含本机控制服务，脚本管理各自的 Python 环境。

```bash
./Wit_Rebot_setup.sh web
./WIT_web/Wit_Rebot_start_ubuntu.sh
```

也可以用 `./WIT_web/Wit_Rebot_setup_ubuntu.sh` 完成同一安装。以后只需执行启动命令，网页默认位于
[127.0.0.1:8088](http://127.0.0.1:8088)。普通连接使用 POS_VEL。打开网页不会使能机械臂。
只有点击普通连接且默认端口 `127.0.0.1:8765` 拒绝连接时，后台才会尝试按当前部署启动本机 `witd`。
自定义端口仅连接已有服务。切换连接前先结束原会话。

仅查看模型或连接另行启动的服务时，可使用轻量模式。该模式不自动启动 `witd`，连接现有实机服务后仍可以控制硬件。

```bash
./Wit_Rebot_setup.sh web --web-only
./WIT_web/Wit_Rebot_start_ubuntu.sh --web-only
```

## 配置与使用

- 活动产品来自 `configs/active.yaml`。Web 只连接已声明 HT 产品的服务。切换产品、部署或控制参数后，重新构建并重启服务。
- 在“机械臂连接”中打开“实机配件与负载”。相机、指环和握把保存到
  `WIT_description/urdf/Wit_Rebot_HT_accessories.yaml`。这会改变整套工程的配件选择。
  更改前断开普通和 ROS 2 会话，停止外部硬件服务。已启动的模型和控制程序需重新加载配置。
- SDK 菜单只提供读取电机状态、查询固件、普通重力补偿、带阻尼重力补偿和速度锁定重力补偿。
  固件查询和七轴设零需要普通连接及相应运行时能力。普通连接进入重力补偿前应先支撑机械臂并确认七轴失能。
- 相机配件用于显示模型和计算负载。网页不打开摄像头、运行视觉抓取或提供命令终端。
  视觉用户请参阅[原生任务说明](../WIT_tasks/README.md)。
- 记录文件默认在 `logs/WIT_web/`，关节位置 CSV 保留弧度，分析图以度显示。本机服务启动日志在 `logs/wit_web/witd.log`。
- 退出实机控制前先按[安全结束流程](../docs/WIT_REBOT_HT_GETTING_STARTED_ZH.md#8-安全结束)确认支撑和失能。
  关闭网页不触发自动回零。Web 服务退出时只请求关闭由自己启动、已确认空闲且失能的 `witd`。
  持位、反馈不明或由其他程序启动的进程会保留。

## Windows 10/11 x64

准备 Git、Miniforge、Visual Studio 2022 Build Tools 的“使用 C++ 的桌面开发”组件和高擎通信板驱动。
在 PowerShell 中从项目根目录执行以下命令。

```powershell
cd WIT_web
.\Wit_Rebot_setup_windows.ps1
.\Wit_Rebot_start_windows.ps1
```

启动时可用 `-WebOnly` 关闭自动启动控制服务，或用 `-NoBrowser` 跳过打开浏览器。
也可以双击 `打开Wit_Rebot上位机.cmd`。普通连接使用 `configs/deployments/Wit_Rebot_HT_windows.yaml`。

需要桌面窗口时，先完成上述安装，再在同一目录生成启动器。

```powershell
$python = Join-Path ((Get-Content .\.windows\environment.txt -Encoding UTF8 -Raw).Trim()) 'python.exe'
& $python -m pip install pyinstaller
.\Wit_Rebot_build_exe.ps1
& '.\dist\WTZN Motion Studio.exe'
```

启动器依赖项目源码和已安装的 Python 环境，请将它保留在 `WIT_web\dist`，可以创建快捷方式。
启动日志为 `WIT_web\.windows\desktop.log`。

## 自检和开发

从仓库根目录执行。检查环境和查询版本不会启动电机通信。

```bash
./Wit_Rebot_setup.sh web --check
./Wit_Rebot_setup.sh web --web-only --check
```

开发验证使用 Node.js 20 和安装了 pytest 的 Web 环境。静态页面随项目提供，使用上位机无需重建前端。

```bash
cd WIT_web/frontend
npm ci
npm test
npm run build
cd ..
.venv/bin/python -m pytest tests -q
```

另行安装 `./Wit_Rebot_setup.sh mujoco` 后，可从仓库根目录运行以下仿真检查。
程序只启动带 `--simulator` 的服务，使用随机本机端口，连接失败时直接结束。
检查范围包括反馈、11 点轨迹、持位时拒绝关闭、回零、空闲关闭、CSV 与 PNG。

```bash
WIT_web/.venv/bin/python WIT_web/tests/smoke_mujoco.py
```

## Panthera-HT Host frontend baseline

The model graph and measurement controller are based on the official
[HighTorque-Robotics/Panthera-HT_Host](https://github.com/HighTorque-Robotics/Panthera-HT_Host)
`main` commit `b0ef69d03de38110431f944d7d68715ff8f732fa`.
Motion Studio uses its own FastAPI backend, launchers, ROS sessions, authorization, teaching,
collision tools and logs. The browser loads the local HT Xacro model from
`/api/robot_description.urdf`. The upstream Flask/Socket.IO hardware backend is excluded.
