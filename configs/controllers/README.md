# Controller profiles

控制器配置是构建期 C++ profile 的唯一参数来源：

- `gravity.yaml`：重力控制增益、比例和力矩限制
- `mit.yaml`：MIT/关节阻抗参数；`pd_execution` 只选择 PD 在电机侧
  (`drive_side`) 或主机侧 (`host_side`) 计算，不改变统一动力学公式
- `posvel.yaml`：POS_VEL 主机侧补偿
- `friction.yaml`：摩擦前馈
- `safety.yaml`：温度、速度和位置容差

当前 DM 产品尚未验证，厂商相关输出参数默认关闭。完成逐轴验证后才能提交新的
参数集。

`panthera_ht/` 保存高擎产品控制器配置。MIT 增益和完整重力比例来自官方
ROS2 `hardware_moveit_rviz_mit.launch.py`，已写入生效数组；`vendor_reference`
同时保留来源，便于上游升级时审计。零位、方向和退出策略仍属于本机标定，不能由
厂家控制增益替代。
