# WIT_core

机械臂底层通信核心。当前只保留 DM 电机链路：

- `transport/`：CAN 传输边界与 DM USB2CAN 串口适配器
- `protocol/`：MIT、POS_VEL 和速度模式的紧凑运动帧
- `vendors/dm/`：DM 电机后端
- `backend/`：统一后端接口和工厂
- `wit_core.config`：DM 产品与实例标定配置加载器

Python 不打开硬件。Web、ROS2 和调试工具通过 `witd` 使用同一硬件所有权和
安全状态机。
