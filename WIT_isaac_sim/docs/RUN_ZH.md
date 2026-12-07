# WIT_isaac_sim 运行与验证

以下命令均从仓库根目录执行：

```bash
cd /path/to/WIT_rebot
```

## 1. 配置和资产检查

这些命令不需要启动 Isaac Sim：

```bash
PYTHONPATH=WIT_isaac_sim python3 -m wit_isaac_sim list
PYTHONPATH=WIT_isaac_sim python3 -m wit_isaac_sim validate
python3 -m pytest WIT_isaac_sim/tests -q
```

`validate` 检查两个产品的 YAML、USD、规范 URDF、地面纹理、关节名称、驱动数组和物理配置。
预期两个产品都显示 `[OK]`。

## 2. 指定 Isaac Sim 安装

CLI 按以下顺序寻找 Isaac Sim Python：

1. `--isaac-python`；
2. 环境变量 `ISAACSIM_PYTHON`；
3. 仓库 `WIT_isaac_sim/env/bin/python`；
4. `--isaac-root` 或 `ISAACSIM_ROOT` 下的 `python.sh`。

推荐设置：

```bash
export WIT_REBOT_ROOT="$(git rev-parse --show-toplevel)"
export ISAACSIM_PYTHON="$WIT_REBOT_ROOT/WIT_isaac_sim/env/bin/python"
test -x "$ISAACSIM_PYTHON" && echo "Isaac Sim runtime 已找到"
```

只检查将要执行的命令：

```bash
PYTHONPATH=WIT_isaac_sim python3 -m wit_isaac_sim run --dry-run
```

## 3. 启动仿真

Panthera-HT 图形模式：

```bash
OMNI_KIT_ACCEPT_EULA=YES PYTHONPATH=WIT_isaac_sim \
  WIT_isaac_sim/env/bin/python -m wit_isaac_sim run \
  --product wit_rebot_ht_v1
```

达妙图形模式：

```bash
PYTHONPATH=WIT_isaac_sim python3 -m wit_isaac_sim run \
  --product dm_rebot_v1
```

无界面运行：

```bash
PYTHONPATH=WIT_isaac_sim python3 -m wit_isaac_sim run \
  --product wit_rebot_ht_v1 --headless
```

预期终端输出产品、显示名、`udp://127.0.0.1:5005`、控制模式、240 Hz 和 USD DOF。
保持该终端运行，以下控制命令从第二个终端执行。

测试启动和自动退出可增加 `--max-frames 240`。

## 4. Physics 和 Mirror 模式

默认 `physics`：

```bash
PYTHONPATH=WIT_isaac_sim python3 -m wit_isaac_sim run --mode physics
```

直接镜像：

```bash
PYTHONPATH=WIT_isaac_sim python3 -m wit_isaac_sim run --mode mirror
```

`physics` 用 PD 驱动和力矩上限追踪目标；`mirror` 直接设置位置，只适合检查模型、坐标和通信。

## 5. 读取状态

```bash
PYTHONPATH=WIT_isaac_sim python3 -m wit_isaac_sim state \
  --product wit_rebot_ht_v1
```

输出包括：

```text
joint_positions: ...六个值...
joint_velocities: ...六个值...
gripper_position: ...
simulation_time: ...
```

这些数值来自当前 Isaac Articulation 的实测状态，不是最后发送的命令副本。

## 6. 六轴最小加加速度轨迹

六个位置按 `joint1`～`joint6` 顺序输入，单位 rad：

```bash
PYTHONPATH=WIT_isaac_sim python3 -m wit_isaac_sim move-joints \
  0 -0.5 -0.5 0 0 0 \
  --product wit_rebot_ht_v1
```

默认按产品最大速度自动计算时长，以 100 Hz 发送五次最小加加速度插值。也可指定：

```bash
PYTHONPATH=WIT_isaac_sim python3 -m wit_isaac_sim move-joints \
  0.2 -0.4 -0.3 0.1 0 0 --duration 3 --rate 100
```

执行后客户端最多等待 2 秒，直到最大位置误差不超过 `0.01 rad` 且最大速度不超过
`0.05 rad/s`，然后打印最终状态。

## 7. 逐轴和夹爪联动测试

```bash
PYTHONPATH=WIT_isaac_sim python3 -m wit_isaac_sim joint-test \
  --product wit_rebot_ht_v1 --amplitude 0.10
```

程序读取当前姿态，对每个关节选择限位空间较大的方向，依次执行“当前值 → 偏移 → 当前值”；
最后执行夹爪“闭合 → 最大开度 → 闭合”。Panthera 最大单指开度为 0.041 m，达妙为 0.05 m。

## 8. FK 和末端目标

查看当前末端 4×4 齐次变换矩阵：

```bash
PYTHONPATH=WIT_isaac_sim python3 -m wit_isaac_sim fk \
  --product wit_rebot_ht_v1
```

只约束目标位置，XYZ 单位为 m：

```bash
PYTHONPATH=WIT_isaac_sim python3 -m wit_isaac_sim move-pose \
  0.30 0.00 0.25 --position-only
```

同时约束位置和 RPY，角度单位为 rad：

```bash
PYTHONPATH=WIT_isaac_sim python3 -m wit_isaac_sim move-pose \
  0.30 0.00 0.25 --rpy 0 1.57 0 --duration 3
```

程序先读取当前状态作为 IK 初值，打印 `success/error/iterations`；IK 失败时返回码为 2，
不会发送轨迹。

## 9. 验证标准

- `validate` 对两个产品均为 `[OK]`；
- receiver 能列出完整六轴和夹爪 DOF；
- `state` 能在超时前收到 5006 端口的匹配 `request_id`；
- 重复或倒序 sequence 不会覆盖新命令；
- `move-joints` 最终位置误差不超过 `0.01 rad`；
- `joint-test` 每轴能返回起始姿态，夹爪能闭合、张开、再闭合；
- FK/IK 使用规范 URDF，目标不可达时不执行运动。

## 10. 常见问题

- 找不到 `python.sh`：设置 `ISAACSIM_ROOT` 或传入 `--isaac-root`。
- 提示必须使用官方 Python：不要直接运行 `receiver.py`，使用 `python -m wit_isaac_sim run`。
- 5005/5006 端口占用：关闭上一轮 receiver 或控制客户端；不要同时启动两个产品。
- 控制命令超时：确认 receiver 保持运行、产品相同且本机防火墙未拦截回环 UDP。
- 关节方向错误：检查产品 YAML 的 `isaac_joint_signs`，不要在客户端额外翻转一次。
- Physics 跟踪慢而 Mirror 正常：检查产品 YAML 的刚度、阻尼、最大力矩和 USD 质量参数。
