# WIT_core

机械臂底层通信核心。生产实机链路使用C++，目录按公共能力和厂商差异组织：

- `include/wit/core/transport`、`src/transport`：CAN传输边界与达妙经典USB2CAN串口适配；
- `include/wit/core/protocol`、`src/protocol`：WIT和DM共用的紧凑运动帧；
- `include/wit/core/vendors/wit`、`src/vendors/wit`：WIT电机后端和私有对象协议；
- `include/wit/core/vendors/dm`、`src/vendors/dm`：DM电机后端；
- `include/wit/core/backend`、`src/backend`：统一后端接口、公共客户端和后端工厂。

`WIT::core`由生产`witd`使用。它包含私有对象访问、紧凑运动帧、
`ICanTransport`与独占传输所有权的电机后端。

保留的小型Python包只服务Web兼容入口：

- `wit_core.config`：加载并校验机器人、标定与控制器配置；
- `wit_core.resources`：唯一对象字典和写入安全规则；
- `wit_core.safety`：参数中心的默认拒绝写入策略。

Python不再直接打开USB2CAN或实现实机运动协议。

`CompactMotionClient`使用Classic CAN 8字节紧凑运动帧。WIT和DM后端复用
该运动通道，但WIT私有对象访问仍与DM隔离。

产品固定映射为：

| 关节 | 电机 | 协议 | 传输 |
|---|---|---|---|
| J1-J3 | BT0511 | WIT_compatible | DM_USB2CAN_SERIAL |
| J4-J7 | BT0405 | WIT_compatible | DM_USB2CAN_SERIAL |

产品事实位于根 `configs/robots/`，实例标定位于 `configs/calibrations/`。
`WIT_web`只读取本包的配置、安全元数据并连接`witd`，不得直接拥有硬件。
后续ROS2、桌面工具或独立服务同样应连接`witd`，不得复制协议、关节范围或
电机型号表。

开发安装：

```bash
python -m pip install -e /home/baitian/WIT_rebot/WIT_core
```

运行无硬件测试：

```bash
python -m pytest -q /home/baitian/WIT_rebot/WIT_core/tests/python
```

C++ 构建方式见 `../docs/BUILD_CPP_ZH.md`。
