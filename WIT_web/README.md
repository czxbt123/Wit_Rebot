# WTZN Motion Studio

本目录将 Motion Studio 集成到 Wit_Rebot 单仓库中，机器人模型、配置、标定、ROS、
MoveIt、视觉环境和脚本均直接使用同一仓库中的现有内容。前端基于高擎官方
Panthera-HT Host，来源和许可证见 `OFFICIAL_FRONTEND_BASELINE.md` 与
`frontend/LICENSE.HighTorque`。

网页不提供任意命令终端，避免额外脚本与当前连接争用串口。顶部“Demo”通过
已经连接的唯一 `witd` 或 ROS 会话运行受控功能；当前提供重力补偿、状态反馈和 CSV
记录入口。需要增加应用时，应扩展固定的后端 API，而不是从网页创建第二个硬件进程。

普通连接直接使用 `WIT_RPC/1`，不依赖 ROS 2。若本机 `witd` 尚未运行，网页会启动
当前 deployment 配置的 `witd`，但不会自动使能电机。MoveIt、RViz 或 ROS 规划场景
再使用连接面板中的 ROS 2 模式。

配件在连接面板的“实机配件与负载”中设置，保存到
`configs/instances/Wit_Rebot_HT_local.yaml`。这是 Web、SDK、ROS、Pinocchio 和
`witd` 共用的唯一实机安装状态；相机、指环或握把变化会同步改变模型与负载的质量、
质心和惯量。必须先断开机械臂才能修改，下次连接时生效。

## 安装与启动

首次使用：

```bash
cd /你的路径/Wit_Rebot/WIT_web
./Wit_Rebot_setup_ubuntu.sh
```

该脚本会创建 Web Python 环境，并按需安装基础编译依赖、获取固定兼容版的
Panthera-HT SDK 与 Ruckig，随后编译和离线自检 `Wit_Rebot_HT` 的 `witd`。它不会
安装 ROS 2、Gazebo、Isaac Sim 或视觉环境，也不会连接、使能或移动电机。首次运行
需要联网，并可能通过 `sudo` 请求安装 Ubuntu 软件包；后续运行会复用现有环境。

构建前端并启动：

```bash
cd ~/WIT_rebot/WIT_web/frontend
npm ci
npm test
npm run build

cd ~/WIT_rebot/WIT_web
WTZN_OPEN_BROWSER=0 ./Wit_Rebot_start_ubuntu.sh
```

默认访问地址为 <http://127.0.0.1:8088>。服务默认仅监听回环地址。

## Demo 与示教

连接普通 WITD 或 ROS 后，点击“Demo”可选择普通、带阻尼或速度锁止重力补偿、查看关节反馈
并按需记录 CSV。所有操作复用当前连接，因此不会产生串口竞争。

“示教”面板提供两种明确的记录来源：

- `仿真目标`：记录网页中拖动 TCP 或关节后形成的目标姿态，无须先发送给实机。
- `实机反馈`：记录 WITD/ROS 返回的最新编码器姿态，适合重力补偿手拖示教。

相同 Demo 仍可在系统终端独立使用：

```bash
python WIT_commissioning/demos/00_Wit_rebot_get_state.py
python WIT_commissioning/demos/01_Wit_rebot_gravity_compensation.py
```

写零、标定和其他维护操作继续在系统终端执行，并遵守各脚本自己的确认流程。

## 开发

```bash
cd ~/WIT_rebot/WIT_web/frontend
npm ci
npm test
npm run build

cd ~/WIT_rebot
WIT_web/.venv/bin/python -m pytest WIT_web/tests -q
```
