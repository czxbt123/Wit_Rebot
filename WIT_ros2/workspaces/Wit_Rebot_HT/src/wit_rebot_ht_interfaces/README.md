# wit_rebot_ht_interfaces

Wit_Rebot_HT 的 ROS 2 自定义消息和服务接口包，不包含控制节点或硬件实现。

## 接口分类

### 消息（`msg/`）

- `ArmPose`：末端位姿和笛卡尔路径标志。
- `ArmStatus`：机械臂、关节和夹爪状态。
- `EndPoseEuler`：末端欧拉位姿反馈。
- `PosCmd`：末端位姿与夹爪组合命令。

### 服务（`srv/`）

- `MoveToJoint`、`MoveToPose`：关节或末端运动请求。
- `Enable`、`GoZero`：使能和回零控制。
- `GripperControl`、`GripperSrv`：夹爪控制。

## 构建

```bash
colcon build --packages-select wit_rebot_ht_interfaces
source install/setup.bash
```

这些定义用于后续兼容扩展，当前版本没有启动对应的自定义 service 节点。教程和
应用应使用标准 `/joint_states`、`FollowJointTrajectory` 和 MoveIt 接口，不能仅因
本包可以构建就假定 `MoveToJoint`、`Enable` 等服务已经在线。
