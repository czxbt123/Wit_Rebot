# WTZN Motion Studio

本目录把 Motion Studio 迁入 `/home/lyl/czx`，机器人模型、配置、标定、ROS、
MoveIt、视觉环境和脚本均直接使用同一仓库中的现有内容。前端基于高擎官方
Panthera-HT Host，来源和许可证见 `OFFICIAL_FRONTEND_BASELINE.md` 与
`frontend/LICENSE.HighTorque`。

网页不复制 Demo 清单，也不逐项适配脚本。顶部“终端”打开一个当前普通用户权限的
交互式 Bash，初始目录固定为仓库根目录。终端使用 xterm.js、WebSocket 和后端 PTY，
支持交互输入、方向键、Tab 补全、窗口尺寸同步及 Ctrl+C。

## 安装与启动

首次使用：

```bash
cd /home/lyl/czx/WIT_web
./Wit_Rebot_setup_ubuntu.sh
```

构建前端并启动：

```bash
cd /home/lyl/czx/WIT_web/frontend
npm ci
npm test
npm run build

cd /home/lyl/czx/WIT_web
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
python WIT_ros2/run.py demo --list
python WIT_commissioning/demos/00_Wit_rebot_get_state.py
```

网页终端与本机终端行为相同，因此运行相机脚本时，原脚本创建的本机桌面窗口保持
原样，不嵌入网页。实机命令、写零、标定和相机操作仍须遵守各脚本自己的确认流程。

## 开发

```bash
cd /home/lyl/czx/WIT_web/frontend
npm ci
npm test
npm run build

cd /home/lyl/czx
WIT_web/.venv/bin/python -m pytest WIT_web/tests -q
```
