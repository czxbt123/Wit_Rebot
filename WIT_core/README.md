# WIT_core

从仓库根目录运行 `./Wit_Rebot_setup.sh runtime`，可加 `--check` 仅检查环境。参见[修改记录](CHANGELOG.md)。

机械臂底层通信核心。HT 与 DM 使用同一后端接口，具体驱动由部署配置选择。

- `transport/`：CAN 传输边界与 DM USB2CAN 串口适配器
- `protocol/`：MIT、POS_VEL 和速度模式的紧凑运动帧
- `vendors/high_torque/` 提供 Panthera-HT 适配
- `vendors/dm/`：DM 电机后端
- `backend/`：统一后端接口和工厂
- `wit_core.config` 从 `configs/active.yaml` 读取产品与实例标定，按电机 ID 组合参数

Python 不打开硬件。Web、ROS2 和调试工具通过 `witd` 使用同一硬件所有权和
安全状态机。
