# WIT commissioning

HT Demo 12、13 共用[绘图流程](../WIT_ros2/docs/EXAMPLES_ZH.md)，默认只预演。用 `--sim` 选择仿真，`--real` 选择实机。
`config/Wit_Rebot_commissioning.yaml` 中的 `drawing` 独立管理绘图限速和轨迹显示阈值。

从仓库根目录运行 `./Wit_Rebot_setup.sh runtime`，可加 `--check` 仅检查环境。参见[修改记录](CHANGELOG.md)。

该目录负责调试入口、应用 Demo 和离线分析。

```text
common/   启动器、公共配置和共享调试代码
demos/    通用调试入口和 Wit_Rebot_HT 的 MoveIt 示例
checks/   运动学与专项检查
analysis/ 将witd CSV转换为位置、误差和TCP图表
config/   调试平台参数
```

产品由 `configs/active.yaml` 选择。

在仓库根目录逐项启动：

```bash
python WIT_commissioning/demos/00_Wit_rebot_get_state.py
python WIT_commissioning/demos/01_Wit_rebot_gravity_compensation.py
python WIT_commissioning/demos/02_Wit_rebot_kinematics.py
```

Wit_Rebot_HT 的 MoveIt 示例在另一终端启动 MoveIt 后单独运行。以笛卡尔正弦为例：

```bash
python WIT_commissioning/demos/Wit_Rebot_HT/10_Wit_rebot_cartesian_sine.py
python WIT_ros2/run.py demo 10_Wit_rebot_cartesian_sine
```

各项功能见 [编号程序说明](demos/README.md)，完整编号和工作区启动方式见
[MoveIt 应用 Demo](../WIT_ros2/docs/EXAMPLES_ZH.md)。
Panthera-HT 单轴或七轴批量电机设零使用 [03_Wit_rebot_set_motor_zero.py](demos/03_Wit_rebot_set_motor_zero.py)。

将运动学或重力补偿CSV转换为PNG图表：

```bash
python WIT_commissioning/analysis/Wit_Rebot_plot_motion_csv.py \
  logs/witd/wit_rebot_ht/witd_kinematics_posvel_xxx.csv
```

如果已知本次运动的末端目标，可叠加目标XYZ并计算最终模型误差：

```bash
python WIT_commissioning/analysis/Wit_Rebot_plot_motion_csv.py \
  logs/witd/wit_rebot_ht/witd_kinematics_posvel_xxx.csv \
  --target-xyz 0.25 0 0.25 --show
```

图中的TCP由编码器反馈和机器人模型计算，不能替代外部测量设备给出的物理精度。

在完成 DM 方向、零位、力矩方向和控制增益验证前，只运行失能预览与离线检查。
