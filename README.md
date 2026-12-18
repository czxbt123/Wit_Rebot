# WIT reBot Monorepo

本仓库采用多包、单活动产品配置结构。底层实时控制使用 C++，算法验证、调参和
上层业务使用 Python。Web、ROS2、视觉和仿真不直接拥有串口或 CAN。

```text
WIT_core/           DM / Panthera-HT 电机后端与统一硬件接口
WIT_description/    多机器人 URDF、Mesh 和模型来源
WIT_pinocchio/      Python 参考算法与 C++ FK/IK/动力学
WIT_visualization/  可选 MeshCat 可视化
WIT_control/        模型无关控制律
WIT_runtime/        唯一硬件所有者 witd 和安全状态机
WIT_commissioning/  通用控制台与离线检查
WIT_tasks/          绘图几何、视觉抓取、放置和执行后端选择
WIT_vision/         RGB-D、标定、YOLO 和 GraspNet
WIT_web/            Motion Studio 网页上位机
WIT_ros2/           ROS2/MoveIt 与 ros2_control 薄适配
WIT_lerobot/        LeRobot 0.7 遥操作、数据采集与策略训练适配
WIT_mujoco/         独立 MuJoCo 物理仿真后端
WIT_gazebo/         独立 Gazebo 物理仿真与 ROS 适配
WIT_isaac_sim/      独立 Isaac Sim/PhysX 仿真后端
configs/            产品、标定、控制器与部署配置
```

## 按应用安装

以下命令从仓库根目录运行，面向 Ubuntu 22.04 x86_64。首次安装需要网络、sudo 权限和足够磁盘。
按需要选择一行即可。命令可以组合，公共依赖只处理一次。安装脚本不会启动实机。

首次下载 Miniforge 时若连接中断，安装器会自动重试最多 3 次。若仍失败，恢复网络后
重新执行同一条安装命令即可。下载进度保存在 `~/.cache/wit_rebot/`，校验并安装成功后自动清理安装包。

| 使用场景 | 命令 | 装好后先检查 |
| --- | --- | --- |
| 原生控制、运动学、MeshCat | `./Wit_Rebot_setup.sh runtime` | [构建与自检](docs/BUILD_CPP_ZH.md) |
| Web 普通连接，含本机 witd | `./Wit_Rebot_setup.sh web` | [上位机](WIT_web/README.md) |
| 仅 Web 前端与后端 | `./Wit_Rebot_setup.sh web --web-only` | `./WIT_web/Wit_Rebot_start_ubuntu.sh --web-only` |
| ROS 2 Humble 和 MoveIt | `./Wit_Rebot_setup.sh ros2` | `python3 WIT_ros2/run.py demo --list` |
| MuJoCo | `./Wit_Rebot_setup.sh mujoco` | [MuJoCo](WIT_mujoco/README.md) |
| Gazebo 与 ROS 2 | `./Wit_Rebot_setup.sh gazebo` | [Gazebo](WIT_gazebo/README.md) |
| Isaac Sim | `./Wit_Rebot_setup.sh isaac` | [Isaac Sim](WIT_isaac_sim/README.md) |
| 相机、YOLO、GraspNet | `./Wit_Rebot_setup.sh vision` | [标定和抓取](WIT_tasks/README.md) |
| LeRobot 数据采集与策略 | `./Wit_Rebot_setup.sh lerobot` | [LeRobot](WIT_lerobot/README.md) |

```bash
# 查看组合安装会做什么
./Wit_Rebot_setup.sh --dry-run ros2 mujoco
# 只检查已有环境
./Wit_Rebot_setup.sh --check ros2 mujoco
# 模块自己的入口也可独立使用
./WIT_mujoco/Wit_Rebot_setup_ubuntu.sh --check
```

单独使用 MuJoCo、Isaac 或原生抓取无需安装 ROS。使用 ROS 联动时把 `ros2` 加在同一条
安装命令中。ROS 安装会构建轻量的 Gazebo 适配包，只有选择 `gazebo` 才安装相应仿真依赖。
Web 普通连接会按当前部署构建和检查 `witd`，不依赖 ROS 2 或视觉。安装完成后运行
`./WIT_web/Wit_Rebot_start_ubuntu.sh`。模块内的 `Wit_Rebot_setup_ubuntu.sh`
与根目录的 `./Wit_Rebot_setup.sh web` 共用同一安装入口。

原生 Python 路径为 `miniforge3/envs/wit-rebot/bin/python`。ROS 使用系统 Python，
相机与推理、Isaac、LeRobot 使用各自兼容的解释器。安装器可复用已有环境，会更新相应依赖。
如需 NVIDIA 驱动或许可，请先按所选模块的要求准备。自检只核对已装软件和离线资源，
不会测量真实机械臂、相机或 GPU 的工作效果。

## 产品与模型

当前活动产品由 `configs/active.yaml` 唯一选择，目前是 `WIT_REBOT_HT_V1`：

- 产品事实：`configs/robots/Wit_Rebot_HT_v1.yaml`
- 实例标定：`configs/calibrations/Wit_Rebot_HT_arm.yaml`
- 活动组合：`configs/active.yaml`
- 机械模型：`WIT_description/urdf/Wit_Rebot_HT.urdf`

切换机器人只修改活动配置组合，不复制运动学、控制器或上位机代码。厂家 SDK
只存在于 `WIT_core` 后端边界，Pinocchio、控制器、runtime、Web 和 ROS2 继续
使用统一接口。

首次连接请看[HT 快速入门](docs/WIT_REBOT_HT_GETTING_STARTED_ZH.md)，
ROS 2 与仿真请看[联调指南](docs/WIT_REBOT_HT_QUICKSTART_TUTORIAL_ZH.md)。
更多内容见[文档入口](docs/README.md)、[构建与测试](docs/BUILD_CPP_ZH.md)
和[总体依赖规则](docs/ARCHITECTURE_ZH.md)。

ROS2、MuJoCo、Isaac Sim 从 `lyl/mit-simulation` 分支迁入后的依赖边界、模型复用和
验证结果见 `docs/SIMULATION_ROS2_INTEGRATION_ZH.md`。
