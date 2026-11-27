# WIT MuJoCo

本目录是仓库统一的 MuJoCo 仿真后端，只保存 MuJoCo 运行必需的代码、产品配置、MJCF 和专用资产。

当前明确区分两个电机配置版本，MuJoCo动作接口保持一致：

| 产品标识 | 电机版本 | 模型目录 | 默认模型 |
|---|---|---|---|
| `panthera_ht_rebot_v1` | Panthera-HT 版本 | `models/panthera_ht_rebot_v1/` | `scene` |
| `dm_rebot_v1` | 达妙电机版本 | `models/dm_rebot_v1/` | `colored` |

两个电机版本统一组合 [WIT公共工作环境](models/common/wit_workcell.xml)。地面网格、工作台、边界、任务方块、圆柱、灯光和相机只有一份来源；`--product` 用于选择对应的电机/执行器模型与资源。

## 快速使用

在仓库根目录 `/path/to/WIT_rebot` 执行：

```bash
# 推荐：启动单终端交互菜单
PYTHONPATH=WIT_mujoco python3 -m wit_mujoco

# 以下命令用于模型检查和直接运行
PYTHONPATH=WIT_mujoco python3 -m wit_mujoco list
PYTHONPATH=WIT_mujoco python3 -m wit_mujoco validate --product all
PYTHONPATH=WIT_mujoco python3 -m wit_mujoco run --product panthera_ht_rebot_v1 --viewer
```

MoveIt连接仿真时使用常驻服务：

```bash
PYTHONPATH=WIT_mujoco python3 -m wit_mujoco serve \
  --product panthera_ht_rebot_v1 --viewer
```

`serve` 默认会打开查看器，因此 `--viewer` 可以省略；只有明确使用
`--headless` 时才不会出现 MuJoCo 窗口。

服务只绑定 `127.0.0.1`，支持持久的 `WIT_MUJOCO/1` 握手与六轴原子
命令/状态交换；ROS2适配器位于 `WIT_ros2/workspaces/common`。该链路不会访问真机。

交互菜单直接使用默认的Panthera-HT 版本，只循环选择6种动作，不再询问电机版本。每个动作完成后输入 `q`，机械臂和场景复位并返回动作菜单；只有按 `Ctrl+C` 才会关闭MuJoCo并退出整个程序。脚本运行时仍可用 `--product` 显式指定已有产品。

查看器默认以 60 Hz 同步画面并隐藏高精度碰撞网格，物理步长仍保持模型设定的 1 ms。调试碰撞时可增加 `--show-collision`；需要调整显示同步频率时使用 `--viewer-fps 30`。

运行时默认启用重力补偿和初始关节姿态保持，机械臂不会因零控制量而塌落。需要观察无控制动力学时增加 `--passive`。

带 `--viewer` 时默认持续运行，关闭窗口才退出；无界面运行默认360秒。两种模式都可通过 `--seconds` 显式指定时长。

安装为开发包后也可以使用 `wit-mujoco` 命令：

```bash
python3 -m pip install -e './WIT_mujoco[test]'
wit-mujoco validate --product all
```

详细说明：

- [目录与边界](docs/ARCHITECTURE_ZH.md)
- [运行、控制与验证](docs/RUN_ZH.md)
- [动作测试例程](examples/actions/README.md)

实机控制、USB/CAN、ROS2、Web 前端和完整第三方仿真器安装均不属于本目录。
