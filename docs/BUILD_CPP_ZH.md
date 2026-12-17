# C++ 离线构建与自检

这些命令不会连接机械臂；只有显式启动带确认参数的实机命令才会使能电机。

## 推荐的 HT 构建入口

新环境从仓库根目录运行 `./Wit_Rebot_setup.sh runtime`。已有依赖时直接执行以下命令。

```bash
miniforge3/envs/wit-rebot/bin/python tools/build_runtime.py
./Wit_Rebot_setup.sh runtime --check
```

脚本使用活动部署中 `runtime.executable` 的构建目录。CMake 校验产品、传输协议与实例，
并在构建目录的 `WIT_runtime/active_paths.txt` 保存输入绝对路径和 SHA256。变更 YAML 或 URDF
后重新构建。切换产品时使用不同目录，避免继承旧缓存。单独验证可以加
`--build-dir build/verify-setup`，自检加同样的目录参数和 `--check`。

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
  -DPython3_EXECUTABLE="$PWD/miniforge3/envs/wit-rebot/bin/python" \
  -DCMAKE_PREFIX_PATH="$PWD/miniforge3/envs/wit-rebot/lib/python3.11/site-packages/cmeel.prefix;/opt/ros/humble"

cmake --build build/cpp-pinocchio --parallel 2
ctest --test-dir build/cpp-pinocchio --output-on-failure
```

手工运行 CMake 时默认读取 `configs/active.yaml`，可传入另一份完整的
`-DWIT_ACTIVE_CONFIG=/path/to/active.yaml`。上面的手动命令用于离线验证，
HT SDK 与实机部署使用本页顶部的统一构建入口。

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

使用 [Web 普通连接](WIT_REBOT_HT_GETTING_STARTED_ZH.md) 时，Web 会尝试启动
`configs/active.yaml` 所选部署的 `runtime.executable`，并传入相应的设备与负载参数。
更新 C++ 或编译配置后先正常结束现有会话，再按本页顶部的命令重建并检查。

服务启动只进入 `ready`，不会自动使能。之后 Web/ROS2/Python 工具只能通过
`WIT_RPC/1` 发送语义化请求，不能再打开同一组设备。不得同时启动厂家 Host、
其他 SDK 示例或第二个 `witd` 占用 `/dev/ttyACM*`。
