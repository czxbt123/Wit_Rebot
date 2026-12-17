# WIT_isaac_sim

从仓库根目录运行 `./Wit_Rebot_setup.sh isaac`，可加 `--check` 仅检查环境。参见[修改记录](CHANGELOG.md)。

Isaac Sim 作为 `witd` 的物理后端接入。官方 pip 版安装在本模块自己的
Python 3.12 环境，避免污染相机、GraspNet 和 ROS2 环境。当前经过实机验证的
Isaac Sim 6.2 环境包含完整运行扩展和离线扩展缓存：

```bash
cd "$(git rev-parse --show-toplevel)"
miniforge3/bin/conda create -y -p WIT_isaac_sim/env python=3.12
UV_HTTP_TIMEOUT=300 miniforge3/bin/uv pip install \
  --python WIT_isaac_sim/env/bin/python \
  'isaacsim[all]==6.2.0.0' 'isaacsim[extscache]==6.2.0.0' \
  --default-index https://pypi.tuna.tsinghua.edu.cn/simple \
  --index https://pypi.nvidia.com \
  --index-strategy unsafe-best-match
```

安装包较大，但安装一次后不需要重复下载。首次运行时需由使用者本人确认
NVIDIA Omniverse EULA。当前 Wit_Rebot_HT 图形入口：

```bash
cd "$(git rev-parse --show-toplevel)"
OMNI_KIT_ACCEPT_EULA=YES PYTHONPATH=WIT_isaac_sim \
  WIT_isaac_sim/env/bin/python -m wit_isaac_sim run \
  --product wit_rebot_ht_v1
```

统一 `witd → Isaac` 控制链路的启动方式：

```bash
OMNI_KIT_ACCEPT_EULA=YES PYTHONPATH="$PWD/WIT_isaac_sim" \
  WIT_isaac_sim/env/bin/python -m wit_isaac_sim.receiver \
  --product wit_rebot_ht_v1 --headless --mode physics

build/wit-rebot-ht-check/WIT_runtime/witd --serve \
  --simulator isaac@127.0.0.1:9767
```

检查是否安装完成，不会启动 GUI，也不会替使用者确认 EULA：

```bash
WIT_isaac_sim/env/bin/python -c \
  "import importlib.metadata as m; print(m.version('isaacsim-core'))"
```

本目录只负责 Isaac Sim 仿真后端，不保存真实硬件驱动、ROS 2 工作区或 Web 前端。
本机运行时放在被 Git 忽略的 `WIT_isaac_sim/env/`，不会提交到 Monorepo。

需要通过 ROS2/MoveIt 使用时，从仓库根目录运行：

```bash
python WIT_ros2/run.py isaac
# 无界面回归测试
python WIT_ros2/run.py isaac --headless
```

该入口仍由本目录提供 PhysX 后端，ROS2只负责启动编排和标准话题适配，不复制USD、
执行器参数或仿真控制器。首次运行前仍须由使用者本人完成 NVIDIA EULA 确认。

## 电机版本

> **版本定义：**`Wit_Rebot_DM` 和 `Wit_Rebot_HT` 用于区分产品及其电机/关节配置，
> 不是把系统划分成两个互不相关的机械臂项目。两者共用同一套机械臂仿真框架和工作环境。

| 产品 ID | 电机版本 | USD 入口 |
|---|---|---|
| `wit_rebot_ht_v1` | Wit_Rebot_HT（高擎电机） | `assets/Wit_Rebot_HT/Wit_Rebot_HT.usda` |
| `dm_rebot_v1` | 达妙电机版本 | `assets/Wit_Rebot_DM/Wit_Rebot_DM.usda` |

两个版本共用 `config/common/workcell.yaml` 中的地面网格、灯光、相机和仿真频率，
并共同引用 `assets/common/WIT_workcell.usda`。共享工作站包含工作台、三块地图目标区、
WIT 品牌蓝前沿和嵌入工作台中央的小尺寸 WIT 标识；运行时只替换机器人 USD、关节映射
和夹爪映射。标识和地图色块均为纯视觉元素，不参与碰撞，工作台本体保留物理碰撞。

视觉规范使用以下固定配色，避免与香蕉、警告和安全状态混淆：

- WIT 品牌蓝：`#216BB3`
- 深海军灰：`#0E1318`
- 工业白：`#F5F7FA`
- 黄色、绿色：只用于任务目标和状态提示

不启动控制后端时，也可以在 Isaac Sim 中直接打开完整预览场景：

```text
assets/scenes/Wit_Rebot_HT_workcell.usda
assets/scenes/Wit_Rebot_DM_workcell.usda
```

默认后端为 PhysX 物理驱动：USD 提供几何、关节、质量、质心和惯量，产品 YAML
提供可替换的执行器 PD/力矩上限。公开夹爪坐标始终是单一开度（米），运行时负责映射到
两个手指关节。状态接口返回 PhysX 测得的位置和速度，而不是回显命令。

## 快速使用

```bash
# 查看产品和检查配置（不需要启动 Isaac Sim）
PYTHONPATH=WIT_isaac_sim python3 -m wit_isaac_sim list
PYTHONPATH=WIT_isaac_sim python3 -m wit_isaac_sim validate

# Wit_Rebot_HT 为首选，Wit_Rebot_DM 为可选版本；入口会自动寻找仓库外置的 Isaac Sim 运行时
PYTHONPATH=WIT_isaac_sim python3 -m wit_isaac_sim run --product wit_rebot_ht_v1
PYTHONPATH=WIT_isaac_sim python3 -m wit_isaac_sim run --product dm_rebot_v1

# 另开终端：状态、逐轴测试、关节轨迹、FK/IK 末端控制
PYTHONPATH=WIT_isaac_sim python3 -m wit_isaac_sim state
PYTHONPATH=WIT_isaac_sim python3 -m wit_isaac_sim joint-test --amplitude 0.10
PYTHONPATH=WIT_isaac_sim python3 -m wit_isaac_sim move-joints 0 -0.5 -0.5 0 0 0
PYTHONPATH=WIT_isaac_sim python3 -m wit_isaac_sim fk
PYTHONPATH=WIT_isaac_sim python3 -m wit_isaac_sim move-pose 0.30 0.00 0.25 --position-only
```

详细目录职责见 [架构说明](docs/ARCHITECTURE_ZH.md)，完整命令、控制输入和验证流程见
[运行、控制与验证](docs/RUN_ZH.md)。
