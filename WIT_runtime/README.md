# WIT runtime

从仓库根目录运行 `./Wit_Rebot_setup.sh runtime`，可加 `--check` 仅检查环境。参见[修改记录](CHANGELOG.md)。

`witd` 是唯一硬件所有者，负责控制循环、使能/失能生命周期、
SafetySupervisor、CommandArbiter、Watchdog、状态缓存和异步日志。

## HT 运行环境

从 `configs/active.yaml` 选择机器人、标定、控制器与部署配置。HT 的部署配置为
`configs/deployments/Wit_Rebot_HT_linux.yaml`，其中 `runtime.executable` 指向编译好的程序。
控制循环默认使用 200 Hz，串口由 HT SDK 后端访问。

在仓库根目录运行以下离线检查，确认当前程序、产品配置及链接库一致。第一行会重新编译，
第二行不会打开串口。具体步骤见[离线构建](../docs/BUILD_CPP_ZH.md)。

```bash
miniforge3/envs/wit-rebot/bin/python tools/build_runtime.py
./Wit_Rebot_setup.sh --check runtime
```

构建期间 `cmake/generate_wit_profile.py` 生成 C++ profile。修改产品 YAML 或 URDF 后需要重新编译。
运行时由 `witd` 接收原生任务和 ROS 2 的命令。HT 实机操作请看[调试说明](../WIT_commissioning/README.md)。

## DM 专用示例

以下示例仅适用于单独构建的 DM 产品。DM 使用 Classic CAN 和 USB 转 CAN 串口适配器。
在 DM 版本下可以先用 `build/cpp-pinocchio-fresh/WIT_runtime/witd --self-test` 离线查看
实测频率、周期数、超期次数和执行时间。

机械臂保持失能时，可先验证 J1～J7 通信与反馈：

```bash
build/cpp-pinocchio-fresh/WIT_runtime/witd --probe-disabled \
  --device /dev/ttyACM0 --rate-hz 25
```

重力补偿测试必须明确选择关节并确认已经托住机械臂。例如只测试 J4：

```bash
build/cpp-pinocchio-fresh/WIT_runtime/witd --gravity-test \
  --device /dev/ttyACM0 --motors 4 --rate-hz 25 --duration-s 10 \
  --confirm-supported
```

`--duration-s 0` 表示运行到 Ctrl+C。配置 `--exit-policy home` 时，正常结束、
输入 `q` 或第一次 Ctrl+C 会以最小 jerk 轨迹慢速回零，然后失能；第二次
Ctrl+C 会中止回零并立即失能。Watchdog、反馈超时、过温、速度越界或通信异常
始终立即失能，不会在故障状态下自动运动。

## FK/IK 小步测试：先 POS_VEL，再 MIT

`--kinematics-test` 使用 J1～J6 的失能反馈做 FK，并在保持当前末端姿态的
同时对世界坐标 XYZ 加一个小偏移，再通过 Pinocchio 求 IK。第一次只运行预览，
不加确认参数，因此不会使能电机：

```bash
build/cpp-pinocchio-fresh/WIT_runtime/witd --kinematics-test \
  --device /dev/ttyACM0 --control-mode posvel --rate-hz 50 \
  --dx 0.005 --dy 0 --dz 0
```

确认终端打印的当前/目标 XYZ、六个关节增量和 FK 复核误差都合理后，托住机械臂、
清空工作空间并准备断电，再执行 POS_VEL：

```bash
build/cpp-pinocchio-fresh/WIT_runtime/witd --kinematics-test \
  --device /dev/ttyACM0 --control-mode posvel --rate-hz 50 \
  --dx 0.005 --dy 0 --dz 0 \
  --move-duration-s 3 --settle-s 1 --velocity-limit 0.05 \
  --confirm-kinematics-test
```

程序采用最小加加速度轨迹走到目标，停稳后沿同一路径回到实测起点，再将 J1～J6
失能。只有 POS_VEL 完整通过并检查 CSV 后，才用同一个偏移测试 MIT：

```bash
build/cpp-pinocchio-fresh/WIT_runtime/witd --kinematics-test \
  --device /dev/ttyACM0 --control-mode mit --rate-hz 25 \
  --dx 0.005 --dy 0 --dz 0 \
  --move-duration-s 3 --settle-s 1 --mit-kp 2 --mit-kd 1 \
  --confirm-kinematics-test
```

MIT 模式的目标位置/速度来自同一条轨迹，TFF 则按实测关节角实时计算 Pinocchio
重力，并使用已标定的六轴比例、力矩限幅和 J4 方向安全偏置。程序没有碰撞检测，
因此 XYZ 偏移硬限制为 20 mm，单关节默认最多变化 0.08 rad；第一次建议只用
5 mm。第一次 MIT 仍建议 25 Hz；通信与日志正常后再分级提高到 50、100、
200 Hz。交互终端启用 `--safe-home-on-exit` 后，`q`、`z` 和第一次 Ctrl+C
会回零再失能；`stop`、第二次 Ctrl+C 以及任何故障都会立即失能。日志保存在
`logs/witd/`。

## 统一受控退出

受控退出由 runtime 的 `ControlledExitExecutor` 执行，控制算法复用
`WIT_control` 的最小 jerk 轨迹。CLI、Web 和后续 ROS2 不各自实现回零算法。
本机 `WIT_RPC/1` 提供以下操作。

- `EXIT home 0.5` 让 J1～J6 以不超过 0.5 rad/s 回零。若从保护持位发起，达到回零验收后才失能。
- `EXIT disable` 立即失能。
- `HOLD` 建立的整机 POS_VEL 会话遇到命令超时或控制连接断开时，`witd` 在各轴反馈有效的前提下锁存最新关节角，进入 `protective_hold`。此时等待显式回零或失能指令。

保护持位需要 `witd` 持续运行，且电机供电和反馈正常。电机反馈超时、过温、超速等故障仍触发底层保护。Web 和 ROS2 共用上述退出指令。

## 自定义正运动学与运动目标

所有关节参数和 RPY 均使用弧度，XYZ 使用米。

自定义 FK 只计算末端位姿，不打开串口/CAN：

```bash
build/cpp-pinocchio-fresh/WIT_runtime/witd --fk-preview \
  --joints '0,-0.5,-1,0,0,0'
```

相对 IK 仍使用世界坐标偏移，正负号决定运动方向：

```bash
build/cpp-pinocchio-fresh/WIT_runtime/witd --kinematics-test \
  --device /dev/ttyACM0 --control-mode posvel --rate-hz 200 \
  --dx -0.003 --dy 0.002 --dz 0 --move-duration-s 4 --settle-s 5
```

绝对 IK 可只指定 XYZ 并保持当前姿态，也可同时指定绝对 RPY：

```bash
build/cpp-pinocchio-fresh/WIT_runtime/witd --kinematics-test \
  --device /dev/ttyACM0 --control-mode posvel --rate-hz 200 \
  --target-xyz '0.260,-0.005,0.220' \
  --target-rpy '0,-0.5,0' --move-duration-s 4 --settle-s 5
```

直接关节运动可以使用绝对目标或相对增量：

```bash
# J2在当前位置基础上向负方向移动0.005 rad
build/cpp-pinocchio-fresh/WIT_runtime/witd --kinematics-test \
  --device /dev/ttyACM0 --control-mode posvel --rate-hz 200 \
  --joint-delta '0,-0.005,0,0,0,0' \
  --move-duration-s 4 --settle-s 5

# 绝对关节目标；必须与当前姿态足够接近
build/cpp-pinocchio-fresh/WIT_runtime/witd --kinematics-test \
  --device /dev/ttyACM0 --control-mode posvel --rate-hz 200 \
  --joint-target '0.03,-0.02,-0.06,-0.01,0.06,-0.01' \
  --move-duration-s 4 --settle-s 5
```

上述运动命令默认都只是失能预览。只有检查方案后添加
`--confirm-kinematics-test` 才会使能。绝对末端平移仍限制为 20 mm、姿态变化
限制为 0.20 rad，单关节变化默认限制为 0.08 rad；五次曲线峰值速度超过
`--velocity-limit` 时会在使能前拒绝运行。

测试结束后分别验收目标点和返回点：最大关节误差不超过 0.01 rad、末端位置
误差不超过 0.5 mm、姿态误差不超过 0.01 rad。即使精度不通过，程序也会尝试
按规划轨迹返回起点并失能，最后以 `Precision acceptance: FAIL` 和退出码 2 报告，
不会再把“正常结束”误报成“精度通过”。
