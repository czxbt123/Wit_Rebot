# WTZN Motion Studio

本目录将 Motion Studio 集成到 Wit_Rebot 单仓库中，机器人模型、配置、标定、ROS、
MoveIt、视觉环境和脚本均直接使用同一仓库中的现有内容。前端基于高擎官方
Panthera-HT Host，来源和许可证见 `OFFICIAL_FRONTEND_BASELINE.md` 与
`frontend/LICENSE.HighTorque`。

网页不复制 Demo 源码。顶部“终端”打开一个当前普通用户权限的交互式 Bash，初始
目录固定为仓库根目录。SDK 的统一 Demo 清单位于 `WIT_sdk/demos.yaml`，网页只读取
清单并把选中的命令插入终端，不会自动执行。终端使用 xterm.js、WebSocket 和后端
PTY，支持交互输入、方向键、Tab 补全、窗口尺寸同步及 Ctrl+C。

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

默认访问地址为 <http://127.0.0.1:8088>。服务默认仅监听回环地址；终端 WebSocket
还会校验浏览器 Origin 与 Host 必须是相同的回环来源。关闭终端面板、浏览器连接或
Web 服务都会终止对应 PTY 和 Bash 进程。

## 终端使用

点击顶部工具栏“终端”，即可运行仓库已有命令。终端标题栏提供三种布局：“画布底部”
只占三维画布宽度并保留两侧控制栏全高，“全宽底部”横跨整个工作区，“浮动”恢复为
浮动窗口；也可以直接拖动标题栏到页面底部的停靠提示区。停靠后拖动终端上方的水平
分隔条可调整高度。例如：

```bash
pwd
python -m wit_rebot_sdk state
python -m wit_rebot_sdk gravity --mode damped
python WIT_ros2/run.py demo --list
python WIT_commissioning/demos/00_Wit_rebot_get_state.py
```

终端自动注入当前 `WITD_ENDPOINT` 和 `WIT_sdk` 的 `PYTHONPATH`。相同 SDK 也能在
网页外安装使用：

```bash
python -m pip install -e 'WIT_core[runtime]' -e WIT_sdk
wit-rebot state
```

网页终端与本机终端行为相同，因此运行相机脚本时，原脚本创建的本机桌面窗口保持
原样，不嵌入网页。实机命令、写零、标定和相机操作仍须遵守各脚本自己的确认流程。

## 开发

```bash
cd ~/WIT_rebot/WIT_web/frontend
npm ci
npm test
npm run build

cd ~/WIT_rebot
WIT_web/.venv/bin/python -m pytest WIT_web/tests -q
```
