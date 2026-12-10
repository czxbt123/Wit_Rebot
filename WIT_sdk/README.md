# Wit_Rebot Python SDK

`wit-rebot-sdk` 是 Web、Demo 和用户程序共用的普通连接接口。它通过
`WIT_RPC/1` 连接本机 `witd`，不依赖 ROS 2，也不直接占用串口或 CAN。

```bash
python -m pip install -e 'WIT_core[runtime]' -e WIT_sdk
python WIT_sdk/examples/00_connect_and_read.py
```

最小程序：

```python
from wit_rebot_sdk import WitRebotClient

with WitRebotClient("127.0.0.1:8765") as robot:
    state = robot.state()
    print(state.motors)
```

需要 MoveIt、RViz 或仿真时再使用 `WIT_ros2`；普通状态读取、关节控制、夹爪和
重力补偿均可直接使用本 SDK。

自动抓取和标定使用 `KinematicsSession` 结构化会话；人工调试仍可使用
`WIT_commissioning/demos/02_Wit_rebot_kinematics.py` 的交互终端。两者共用同一个
C++ 控制器，但 SDK 不解析中文提示文字。

```python
from wit_rebot_sdk import KinematicsSession

# 只有明确完成实机安全确认后才能创建会话。
with KinematicsSession(".", "posvel", safety_confirmed=True) as arm:
    arm.execute_command("jr 0 0.5 1.0 -0.5 0 0", "ready", "ready")
    print(arm.read_joints())
```

`safety_confirmed=True` 只用于明确标记调用方已经完成安全检查；SDK 不会绕过
`witd` 的限位、反馈超时、受控回零和失能逻辑。

也可以不安装，直接在仓库根目录运行统一 CLI（Web 终端已自动配置
`PYTHONPATH`）：

```bash
python -m wit_rebot_sdk state
python -m wit_rebot_sdk gravity --mode damped
python -m wit_rebot_sdk movej 0 0.5 1.0 -0.5 0 0 --velocity 0.2
```

Web 快捷命令读取 `WIT_sdk/demos.yaml`，只负责把同一条命令放入终端；Demo
实现不会复制到 `WIT_web`。
