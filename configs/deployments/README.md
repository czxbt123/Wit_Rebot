# Deployment profiles

保存具体机器和电脑的部署差异，例如设备别名、日志路径和运行时频率。
串口路径/COM 口不应写进产品模型配置，也不应由 Web、ROS2 各维护一份。
Windows 或另一台 Ubuntu 主机应新增部署文件，不修改机器人事实或控制器参数。

`runtime.executable` 必须指向与该机器人profile一起编译的 `witd`。Python
启动器根据 `configs/active.yaml -> deployment` 选择它；如果文件不存在会直接
报错，不会回退到另一种机器人的二进制。

`Wit_Rebot_HT_linux.yaml` 使用高擎官方 SDK 的 USB 虚拟串口链路：设备前缀
`/dev/ttyACM`、4,000,000 baud。该链路不是 DM 紧凑 CAN 帧，也不是主机直接
使用 SocketCAN；必须选择独立的 HighTorque backend。
