# C++ 离线构建与自检

这些命令不会连接机械臂；只有显式启动带确认参数的实机命令才会使能电机。

## 基础协议、控制器和 witd 安全骨架

```bash
cd "$(git rev-parse --show-toplevel)"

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
cd "$(git rev-parse --show-toplevel)"

cmake -S . -B build/cpp-pinocchio \
  -DWIT_BUILD_TESTS=ON \
  -DWIT_BUILD_RUNTIME=ON \
  -DWIT_WITH_PINOCCHIO=ON \
  -DCMAKE_PREFIX_PATH="$PWD/miniforge3/envs/wit-pinocchio/lib/python3.11/site-packages/cmeel.prefix;/opt/ros/humble"

cmake --build build/cpp-pinocchio --parallel 2
ctest --test-dir build/cpp-pinocchio --output-on-failure
```

未显式传入产品 profile 时，该测试使用 CMake 的 DM 默认值；Panthera-HT 完整
构建参数见 `vendors/high_torque/Wit_Rebot_HT_ADAPTER_ZH.md`。两种构建都会真实加载
对应 URDF 并计算一次有限的重力向量，但不会创建 CAN/串口连接。

## 检查 200 Hz runtime 调度

```bash
build/cpp/WIT_runtime/witd --self-test
```

该命令运行一秒离线固定周期线程，输出 `measured_rate_hz`、`cycles`、
`deadline_misses`、最大周期、最大唤醒延迟和最大执行时间。它不会打开串口。

`RuntimeCore` 在硬件模式下使用同一周期线程重发最新锁存的命令。每个待
使能关节必须先提供预装载命令；命令源停止更新超过 Watchdog 时间后，线程按
反向顺序失能活动关节。DM 与 Panthera-HT 分别由自己的 `IMotorBackend` 处理
厂家通信，runtime 只使用统一状态和命令类型。

控制循环在发送命令后才记录新反馈，因此工具用第 N-1 帧姿态验证第 N 帧记录的
模型重力矩；第一帧没有前序姿态，会自动跳过模型对比。

## 启动唯一硬件所有者

当前 Wit_Rebot_HT 构建示例：

```bash
./build/wit-rebot-ht/WIT_runtime/witd \
  --serve --instance-id wit_rebot_ht --backend high_torque \
  --vendor-config configs/vendors/high_torque/Wit_Rebot_HT_follower_sdk.yaml \
  --rpc-host 127.0.0.1 --rpc-port 8765
```

服务启动只进入 `ready`，不会自动使能。之后 Web/ROS2/Python 工具只能通过
`WIT_RPC/1` 发送语义化请求，不能再打开同一组设备。不得同时启动厂家 Host、
其他 SDK 示例或第二个 `witd` 占用 `/dev/ttyACM*`。
