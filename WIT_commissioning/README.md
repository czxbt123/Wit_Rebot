# WIT commissioning

该目录只保留与厂商无关的控制台和离线检查工具：

```text
common/   启动器和公共配置加载
console/  重力补偿与正逆运动学交互入口
checks/   不控制实机的运动学和数据检查
analysis/ 将witd CSV转换为位置、误差和TCP图表
config/   调试平台参数
```

当前硬件配置为尚未实机验证的 DM backend。旧厂商电机的专项自动调参程序、
端点补偿和实验记录已删除，不能把旧参数直接用于 DM 电机。

启动交互运动学控制台：

```bash
python WIT_commissioning/console/kinematics_console.py
```

启动重力补偿控制台：

```bash
python WIT_commissioning/console/gravity_console.py
```

将运动学或重力补偿CSV转换为PNG图表：

```bash
python WIT_commissioning/analysis/plot_motion_csv.py \
  logs/witd/panthera_ht/witd_kinematics_posvel_xxx.csv
```

如果已知本次运动的末端目标，可叠加目标XYZ并计算最终模型误差：

```bash
python WIT_commissioning/analysis/plot_motion_csv.py \
  logs/witd/panthera_ht/witd_kinematics_posvel_xxx.csv \
  --target-xyz 0.25 0 0.25 --show
```

图中的TCP由编码器反馈和机器人模型计算，不能替代外部测量设备给出的物理精度。

在完成 DM 方向、零位、力矩方向和控制增益验证前，只运行失能预览与离线检查。
