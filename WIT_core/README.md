# WIT_core

跨 Windows/Ubuntu 共用的机械臂核心包。这里仅包含与界面和 ROS 无关的能力：

- `wit_core.config`：根产品、标定与控制器配置的加载和严格校验；
- `wit_core.protocol`：`WIT_compatible` 帧编码、解码与对象字典；
- `wit_core.transport`：当前生产使用的 `WIT_USB2CAN` 传输适配；
- `wit_core.interfaces`：控制命令、状态和硬件端口接口。

同一包还提供 C++17 的 `WIT::core`：私有对象访问协议、紧凑运动帧、
`ICanTransport` 与独占传输所有权的 `WitMotorClient`。C++ 版本供生产 `witd`
使用；Python 版本供 Web 兼容入口、测试和工具使用。

`CompactMotionClient` 使用 Classic CAN 8 字节紧凑运动帧。WIT 和 DM 后端可
复用该运动通道，但各自的厂商对象访问仍保持隔离。

产品固定映射为：

| 关节 | 电机 | 协议 | 传输 |
|---|---|---|---|
| J1-J3 | BT0511 | WIT_compatible | WIT_USB2CAN |
| J4-J7 | BT0405 | WIT_compatible | WIT_USB2CAN |

产品事实位于根 `configs/robots/`，实例标定位于 `configs/calibrations/`。
`WIT_web` 目前通过兼容包装器调用本包；后续 ROS2、桌面工具或独立服务应连接
`witd`，不得复制协议、关节范围或电机型号表。

开发安装：

```bash
python -m pip install -e /home/baitian/WIT_rebot/WIT_core
```

运行无硬件测试：

```bash
python -m pytest -q /home/baitian/WIT_rebot/WIT_core/tests
```

C++ 构建方式见 `../docs/BUILD_CPP_ZH.md`。
