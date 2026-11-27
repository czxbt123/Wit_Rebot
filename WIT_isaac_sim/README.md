# WIT_isaac_sim

本目录只负责 Isaac Sim 仿真后端，不保存真实硬件驱动、ROS 2 工作区、Web 前端、
URDF/Mesh 源文件或完整 Isaac Sim 安装包。

## 电机版本

> **版本定义：**“达妙”和“Panthera-HT”用于区分电机及其驱动/关节配置，
> 不是把系统划分成两个互不相关的机械臂项目。两者共用同一套机械臂仿真框架和工作环境。

| 产品 ID | 电机版本 | USD 入口 |
|---|---|---|
| `panthera_ht_rebot_v1` | Panthera-HT 版本 | `assets/panthera_ht_rebot_v1/panthera_ht_isaac.usda` |
| `dm_rebot_v1` | 达妙电机版本 | `assets/dm_rebot_v1/reBot_B601_DM.usda` |

两个版本共用 `config/common/workcell.yaml` 中的地面网格、灯光、相机和仿真频率，
运行时只替换机器人 USD、关节映射和夹爪映射。

默认后端为 PhysX 物理驱动：USD 提供几何、关节、质量、质心和惯量，产品 YAML
提供可替换的执行器 PD/力矩上限。公开夹爪坐标始终是单一开度（米），运行时负责映射到
两个手指关节。状态接口返回 PhysX 测得的位置和速度，而不是回显命令。

## 快速使用

```bash
# 查看产品和检查配置（不需要启动 Isaac Sim）
PYTHONPATH=WIT_isaac_sim python3 -m wit_isaac_sim list
PYTHONPATH=WIT_isaac_sim python3 -m wit_isaac_sim validate

# Panthera-HT为首选，达妙为可选版本；入口会自动寻找仓库外置的 Isaac Sim 运行时
PYTHONPATH=WIT_isaac_sim python3 -m wit_isaac_sim run --product panthera_ht_rebot_v1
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
