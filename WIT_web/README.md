# WTZN Motion Studio

`WIT_web` 现在是纯上位机：负责界面、HTTP/WebSocket、参数表单、曲线和
URDF 预览，不再加载 `python-can`、`pyserial`、MotorBridge，也不打开
COM/tty/CAN 设备。

每条机械臂由一个独立 C++ 进程 `witd` 唯一拥有：

```text
WIT_web / ROS2 / Python tools
             │ WIT_RPC/1（仅 127.0.0.1）
             ▼
       witd(WIT) / witd(DM)
             │ DM-compatible motion + vendor backend
             ▼
          J1 ... J7
```

客户端断开、退出或超过运行时心跳期限时，`witd` 会失能活动电机。对象字典
访问也由 `witd` 串行执行；通用参数页不能写控制字、通信、固件、保存/恢复等
运行时专属对象。

RPC 允许 Web、ROS2 等多个本机观察客户端同时连接，但只有一个客户端能持有
运动控制租约；另一个客户端仍可查看状态，不能抢占运动命令。全部失能可作为
安全停止请求，租约持有者断开后租约自动释放。

## Ubuntu 启动

先编译，并分别启动两条总线的硬件所有者。两个相同USB2CAN必须通过udev固定为
不同设备别名，不能依赖可能变化的 `/dev/ttyACM0/1`：

```bash
cd /home/baitian/WIT_rebot
cmake --build build/cpp-pinocchio-fresh -j2
./build/cpp-pinocchio-fresh/WIT_runtime/witd \
  --serve \
  --instance-id wit_arm \
  --backend wit \
  --device /dev/wit_arm_can \
  --rpc-host 127.0.0.1 \
  --rpc-port 8765
```

这个命令只打开适配器并进入 `ready`，不会自行使能电机。保持该终端运行，
另开终端启动 Web：

```bash
cd /home/baitian/WIT_rebot/WIT_web
./setup_ubuntu.sh       # 首次运行
./start_ubuntu.sh
```

浏览器打开 <http://127.0.0.1:8088>。连接项默认只列出 `wit_arm/8765`。
如需改用DM机械臂，先停止当前 `witd`，再用 `--backend dm` 在同一端口启动；
两条机械臂不同时连接。

需要自定义端点时设置：

```bash
export WITD_ENDPOINTS='arm=127.0.0.1:8765'
```

## Windows

Windows 架构相同：先启动 `witd.exe --serve --device COMx`，再运行上位机。
Web EXE 不携带第二套电机 SDK；发布包应同时分发由同一源码构建的 `witd.exe`。

## 职责边界

- `WIT_core`：共用紧凑运动帧、WIT/DM backend、对象字典与 USB2CAN 传输。
- `WIT_runtime/witd`：200 Hz 周期、状态机、安全检查、命令仲裁、硬件所有权。
- `WIT_control`：控制器和重力补偿算法。
- `WIT_pinocchio`：纯模型、FK/IK 和动力学算法，不通信。
- `WIT_web`：上位机客户端，不包含硬件驱动。
- `WIT_ros2`：后续接入同一个 `WIT_RPC/1` runtime，不再创建第二个串口连接。

## 安全说明

1. `witd` 只监听本机，避免网络侧直接获得电机控制权。
2. 使能前必须先扫描并取得实际位置；POS_VEL 会以实际位置预装载后再使能。
3. 所有位置命令同时经过产品限位和本次会话软件限位。
4. 参数读写要求全失能；危险对象只能走专门维护流程。
5. Web 断开会触发统一失能；硬件急停/断电仍是最终安全措施。
