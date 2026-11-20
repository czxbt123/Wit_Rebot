# WIT commissioning

该目录只保留与厂商无关的控制台和离线检查工具：

```text
common/   启动器和公共配置加载
console/  重力补偿与正逆运动学交互入口
checks/   不控制实机的运动学和数据检查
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

在完成 DM 方向、零位、力矩方向和控制增益验证前，只运行失能预览与离线检查。
