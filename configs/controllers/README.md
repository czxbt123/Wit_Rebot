# Controller profiles

控制器配置按机器人产品隔离，是构建期 C++ profile 的唯一参数来源：

- `<robot>/gravity.yaml`：重力控制增益、比例和力矩限制
- `<robot>/gravity_lock.yaml`：末端速度锁止、跟随与重新锁止参数
- `<robot>/mit.yaml`：MIT/关节阻抗参数；`pd_execution` 只选择 PD 在电机侧
  (`drive_side`) 或主机侧 (`host_side`) 计算，不改变统一动力学公式
- `<robot>/posvel.yaml`：POS_VEL 主机侧补偿
- `<robot>/friction.yaml`：摩擦前馈
- `<robot>/safety.yaml`：温度、速度和位置容差

`Wit_Rebot_DM/` 保存 DM 产品配置。当前 DM 产品尚未验证，厂商相关输出参数默认关闭；
完成逐轴验证后才能提交新的参数集。

`Wit_Rebot_HT/` 保存高擎产品控制器配置。MIT 增益和完整重力比例来自官方
ROS2 `hardware_moveit_rviz_mit.launch.py`，已写入生效数组；`vendor_reference`
同时保留来源，便于上游升级时审计。零位、方向和退出策略仍属于本机标定，不能由
厂家控制增益替代。

`gravity.yaml` 的阻尼模式允许手动拖动；`gravity_lock.yaml` 在静止时锁住
当前位置，并用完整动力学外力残差区分持续手推和松手后的惯性滑动。只有外力与速度
同时成立才保持 FOLLOW；松手后进入 BRAKING，以独立阻尼停稳后再进入 LOCKED。
两种重力模式不能混为同一个 Kp 配置，否则普通重力补偿会意外把机械臂拉回启动姿态。
