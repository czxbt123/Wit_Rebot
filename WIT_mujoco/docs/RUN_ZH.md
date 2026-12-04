# WIT_mujoco 运行与验证

以下命令均从仓库根目录执行：

```bash
cd /path/to/WIT_rebot
```

本文保持当前未安装包的运行方式，即使用 `PYTHONPATH=WIT_mujoco`，不要求使用
`wit-mujoco` 命令。

## 1. 安装与静态检查

若尚未安装依赖：

```bash
python3 -m pip install -e './WIT_mujoco[test]'
```

列出产品并加载全部模型做短时步进：

```bash
PYTHONPATH=WIT_mujoco python3 -m wit_mujoco list
PYTHONPATH=WIT_mujoco python3 -m wit_mujoco validate --product all
```

预期列出 Panthera-HT 的 `scene`，以及达妙的 `colored/stl/kinematic/simple`；每个模型
输出 `通过`、`nq/nv/nu` 和步数，不能出现缺失关节、Mesh、NaN 或 Inf。

## 2. 最简单的启动方式：动作菜单

Panthera-HT（默认）：

```bash
PYTHONPATH=WIT_mujoco python3 -m wit_mujoco
```

达妙：

```bash
PYTHONPATH=WIT_mujoco python3 -m wit_mujoco menu --product dm_rebot_v1
```

等价的模块入口：

```bash
PYTHONPATH=WIT_mujoco python3 -m wit_mujoco
PYTHONPATH=WIT_mujoco python3 -m wit_mujoco menu --product dm_rebot_v1
```

菜单输入 `1`～`6`：

| 输入 | 动作 | 预期效果 |
|---|---|---|
| `1` | Home | 平滑回到配置的 Home 姿态 |
| `2` | 单关节位置 | 按提示选择关节、目标和时长，运动后报告误差 |
| `3` | 单关节正弦 | 按提示输入关节、振幅、频率和时长 |
| `4` | 多点轨迹 | 执行 `config/actions/Wit_Rebot_joint_sequence.yaml` |
| `5` | 重力补偿对比 | 切换控制并观察有/无保持的差异 |
| `6` | 方块接触 | Panthera 场景中执行夹爪与红色方块接触测试 |

程序会在本机自动选择空闲端口，动作完成后继续显示菜单；按 `Ctrl+C` 才退出。

## 3. 直接运行模型

打开 Panthera-HT 查看器并保持初始姿态：

```bash
PYTHONPATH=WIT_mujoco python3 -m wit_mujoco run \
  --product panthera_ht_rebot_v1 --viewer
```

观察自然动力学：

```bash
PYTHONPATH=WIT_mujoco python3 -m wit_mujoco run \
  --product panthera_ht_rebot_v1 --viewer --passive
```

运行达妙简化模型：

```bash
PYTHONPATH=WIT_mujoco python3 -m wit_mujoco run \
  --product dm_rebot_v1 --model simple --viewer
```

无界面运行 2 秒：

```bash
PYTHONPATH=WIT_mujoco python3 -m wit_mujoco run \
  --product panthera_ht_rebot_v1 --seconds 2
```

`--viewer-fps` 只改变渲染同步频率；`--show-collision` 显示 group 3 的碰撞几何。

## 4. 常驻服务和动作脚本

终端 1 启动服务：

```bash
cd /path/to/WIT_rebot
PYTHONPATH=WIT_mujoco python3 -m wit_mujoco serve \
  --product panthera_ht_rebot_v1 --viewer
```

预期看到：

```text
MuJoCo 控制服务已启动：tcp://127.0.0.1:8765
当前机械臂：机械臂（Panthera-HT 版本） / scene
```

服务器环境可以改用 `--headless`。终端 2 发送动作：

```bash
cd /path/to/WIT_rebot
PYTHONPATH=WIT_mujoco python3 WIT_mujoco/examples/actions/01_Wit_rebot_home_pose.py
PYTHONPATH=WIT_mujoco python3 WIT_mujoco/examples/actions/02_Wit_rebot_single_joint_step.py \
  --joint joint1 --target 0.3 --duration 2
PYTHONPATH=WIT_mujoco python3 WIT_mujoco/examples/actions/03_Wit_rebot_joint_sine.py \
  --joint joint1 --amplitude 0.3 --frequency 0.5 --duration 10
PYTHONPATH=WIT_mujoco python3 WIT_mujoco/examples/actions/04_Wit_rebot_joint_sequence.py
PYTHONPATH=WIT_mujoco python3 WIT_mujoco/examples/actions/05_Wit_rebot_gravity_compensation.py
PYTHONPATH=WIT_mujoco python3 WIT_mujoco/examples/actions/06_Wit_rebot_contact_test.py
```

动作脚本退出不会停止服务，可以继续发送下一条命令。最后在终端 1 按 `Ctrl+C`。

## 5. 验证

运行自动测试：

```bash
python3 -m pytest WIT_mujoco/tests -q
```

重点验收：

- 全部登记模型能够加载并步进；
- 初始姿态保持 1 秒后的最大误差小于 `1e-5 rad`；
- 单轴目标测试最终误差小于 `0.01 rad`；
- `hello` 返回 `WIT_MUJOCO/1`、正确产品、模型、关节名和物理步长；
- 错误 `product_id` 被拒绝；
- Panthera 夹爪反馈左右大小相等、符号相反。

## 6. 与 ROS2 的关系

当前源码中没有 MuJoCo ros2_control 插件，也没有 `wit_ros2 --entrypoint mujoco`。
`WIT_mujoco` 和 `WIT_ros2` 应分别启动、分别验证。`wit_mujoco serve` 的
`WIT_MUJOCO/1` 也不能替代真机 `witd` 的 `WIT_RPC/1`。

## 7. 常见问题

- `No module named wit_mujoco`：确认位于仓库根目录，并保留 `PYTHONPATH=WIT_mujoco`。
- 8765 端口占用：关闭上一轮 `wit_mujoco serve`，或两端同时指定另一个 `--port`。
- 查看器打不开：先用 `--headless` 验证模型和控制服务。
- 动作无法连接：先启动 `serve`，并确认产品、主机和端口一致。
- 目标越界：检查 MJCF 关节范围和动作参数，不要绕过服务端限位。
