# C++ 离线构建与自检

这些命令不会连接机械臂；`platform/active.yaml` 的硬件迁移闸门当前保持关闭。

## 基础协议、控制器和 witd 安全骨架

```bash
cd /home/baitian/WIT_rebot

cmake -S . -B build/cpp \
  -DWIT_BUILD_TESTS=ON \
  -DWIT_BUILD_RUNTIME=ON \
  -DWIT_WITH_PINOCCHIO=OFF

cmake --build build/cpp --parallel 2
ctest --test-dir build/cpp --output-on-failure
build/cpp/WIT_runtime/witd --self-test
```

正确的自检输出应包含：

```json
{"service":"witd","state":"ready","hardware_enabled":false,"mode":"offline_self_test"}
```

## 使用现有 conda 环境构建 C++ Pinocchio

```bash
cd /home/baitian/WIT_rebot

cmake -S . -B build/cpp-pinocchio \
  -DWIT_BUILD_TESTS=ON \
  -DWIT_BUILD_RUNTIME=ON \
  -DWIT_WITH_PINOCCHIO=ON \
  '-DCMAKE_PREFIX_PATH=/home/baitian/WIT_rebot/miniforge3/envs/wit-pinocchio/lib/python3.11/site-packages/cmeel.prefix;/opt/ros/humble'

cmake --build build/cpp-pinocchio --parallel 2
ctest --test-dir build/cpp-pinocchio --output-on-failure
```

该测试会真实加载 `WIT_description/urdf/ReBot_Arm_WIT.urdf` 并计算一次有限的
重力向量，但不会创建任何 CAN/串口连接。

## 回放 Python 重力补偿日志

```bash
build/cpp/WIT_control/wit_replay_compare \
  WIT_commissioning/records/gravity/python_full_arm_reference_20261110_085025.csv
```

回放比较的是 MIT 命令中的 TFF：`Pinocchio重力矩 × 实际比例`，再叠加 J4
方向安全偏置与锁止积分并执行力矩限幅。Kp、Kd、目标位置和目标速度是独立的
MIT 字段，不会重复加进 TFF。

构建了 C++ Pinocchio 后，可同时重算模型重力矩：

```bash
build/cpp-pinocchio/WIT_control/wit_replay_compare \
  WIT_commissioning/records/gravity/python_full_arm_reference_20261110_085025.csv \
  --urdf WIT_description/urdf/ReBot_Arm_WIT.urdf
```

## 检查 200 Hz runtime 调度

```bash
build/cpp/WIT_runtime/witd --self-test
```

该命令运行一秒离线固定周期线程，输出 `measured_rate_hz`、`cycles`、
`deadline_misses`、最大周期、最大唤醒延迟和最大执行时间。它不会打开串口。

`RuntimeCore` 在硬件模式下使用同一周期线程重发最新锁存的命令。每个待
使能关节必须先提供预装载命令；命令源停止更新超过 Watchdog 时间后，线程按
反向顺序失能活动关节。C++ WIT_USB2CAN 串口 transport、运动反馈、MIT、
POS_VEL、速度模式和私有对象访问均已接入。

控制循环在发送命令后才记录新反馈，因此工具用第 N-1 帧姿态验证第 N 帧记录的
模型重力矩；第一帧没有前序姿态，会自动跳过模型对比。

## 启动唯一硬件所有者

```bash
./build/cpp-pinocchio/WIT_runtime/witd \
  --serve --instance-id wit_arm --backend wit \
  --device /dev/wit_arm_can --rpc-host 127.0.0.1 --rpc-port 8765
```

服务启动只进入 `ready`，不会自动使能。之后 Web/ROS2/Python 工具只能通过
`WIT_RPC/1` 发送语义化请求，不能再打开同一个 tty。不得同时启动归档的 Python
实机脚本或其他上位机占用 `/dev/ttyACM0`。
