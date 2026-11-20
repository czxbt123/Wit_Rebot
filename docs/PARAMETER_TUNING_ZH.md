# WIT reBot 参数入口与调参规则

## 一、当前代码链路

```text
Web / Vision / ROS2 / Commissioning
                  |
          本机 RPC / 调试入口
                  |
        WIT_runtime/witd（唯一硬件所有者）
          /          |             \
 WIT_control   WIT_pinocchio      WIT_core
  控制律        FK/IK/重力模型      协议/USB2CAN
                  |
          WIT_description/URDF
```

- `WIT_core`：电机协议、对象字典、USB 转 CAN 和公共类型。
- `WIT_description`：URDF、Mesh、惯量和坐标系。
- `WIT_pinocchio`：FK、IK、Jacobian、动力学和重力模型。
- `WIT_control`：minimum-jerk、重力控制和控制算法，不直接访问硬件。
- `WIT_runtime`：200 Hz 循环、安全、状态机、命令发送和电机生命周期。
- `WIT_commissioning`：实机测试、调参和标定入口；硬件动作仍由 `witd` 执行。
- `WIT_vision`：相机、内参、手眼标定和后续视觉抓取。
- `WIT_visualization`：MeshCat 显示，不参与实机闭环。

根文件 `configs/active.yaml` 选择当前机器人、标定、部署和控制器配置。

## 二、常用参数在哪里改

| 要调整的内容 | 唯一参数入口 | 主要字段 | 修改后 |
|---|---|---|---|
| MIT 轨迹刚度/阻尼 | `configs/controllers/mit.yaml` | `kp`、`kd` | 重新编译并低速验证 |
| MIT 重力前馈 | `configs/controllers/mit.yaml` | `tau_scale` | 重新编译并托住机械臂验证 |
| MIT J4 正反向摩擦补偿 | `configs/controllers/mit.yaml` | `negative_direction_bias_nm`、`positive_direction_bias_nm` | 重新编译并做双向往返 |
| MIT 到位积分 | `configs/controllers/mit.yaml` | `hold_integral_*` | 重新编译；过大会振荡 |
| POS_VEL 全局静差补偿 | `configs/controllers/posvel.yaml` | `position_bias_rad`、`fade_*` | 重新编译并测试多个姿态 |
| 重力补偿 | `configs/controllers/gravity.yaml` | `kp`、`kd`、`tau_scale`、`torque_limit_nm` | 重新编译并逐轴验证 |
| 温度/速度/边界保护 | `configs/controllers/safety.yaml` | 各类 `*_limit_*` | 重新编译；不可为追求性能放宽 |
| 电机内部三环建议值 | `configs/controllers/motor_defaults.yaml` | `vel_kp/ki`、`pos_kp/ki` | 不自动生效；在 Web 参数中心人工写入和保存 |
| 关节方向和零位 | `configs/calibrations/development_arm.yaml` | `direction`、`zero_offset_rad` | 重新编译；会改变所有模型坐标 |
| 串口、波特率、频率 | `configs/deployments/development_linux.yaml` | `device`、`baud`、`control_rate_hz` | Python 启动器下次启动生效；建议仍重建 profile |
| 轨迹时间和速度 | `WIT_commissioning/config/commissioning.yaml` | `move_duration_s`、`joint_velocity_limits_rad_s`、`settle_*` | 下次启动生效，无需编译 |
| 固定 A/B 调参点 | `WIT_commissioning/config/commissioning.yaml` | 各 autotune 工具的 `start/target/waypoint` | 下次启动生效 |
| 相机分辨率/帧率 | `WIT_vision/camera/geminiproplus/config/camera.yaml` | `streams.color/depth` | 重启相机程序，无需编译 |
| 标定板尺寸/字典 | `WIT_vision/camera/geminiproplus/calibration/board.yaml` | 棋盘格和 ArUco 参数 | 重新采集标定数据 |
| 彩色内参 | `WIT_vision/camera/geminiproplus/calibration/intrinsics.yaml` | `camera_matrix`、`distortion` | 下次视觉程序启动生效 |
| 手眼外参 | `WIT_vision/camera/geminiproplus/calibration/hand_eye.yaml` | `gripper_from_camera` | 下次视觉程序启动生效 |
| 机器人几何/坐标系 | `WIT_description/urdf/ReBot_Arm_WIT.urdf` | joint `origin/axis`、link | 重新跑 FK/IK 与标定验证 |

`configs/controllers/friction.yaml` 目前全部为零，是六轴摩擦辨识的预留配置；
尚未完成辨识前不要开启。`configs/payloads/` 目前保存负载模板，尚未作为当前
手眼标定误差的直接修正项。

## 三、MIT 参数怎么理解

- `kp`：位置误差产生的恢复力矩。过小会软、到位偏差大；过大会硬、抖动。
- `kd`：速度阻尼。过小容易过冲，过大会发涩、运动一卡一卡。
- `tau_scale`：Pinocchio 重力矩比例，不是 Kp/Kd。
- `negative/positive_direction_bias_nm`：克服方向相关静摩擦，必须双向分别验证。
- `hold_integral_ki_nm_per_rad_s`：到位后消除剩余静差的速度。
- `hold_integral_limit_nm`：到位积分最大力矩，必须小步增加。
- `hold_integral_decay_nm_per_s`：离开端点时释放上一姿态积分记忆的速度。

当前正式值在 `configs/controllers/mit.yaml`，不要把实验值直接写进
`WIT_runtime/src/witd_main.cpp`。

## 四、POS_VEL 参数怎么理解

`position_bias_rad` 是主机在所有 POS_VEL 目标上叠加的通用位置补偿。
J3/J4 当前有全局平均值；J2 会随姿态改变方向，所以没有使用单一全局补偿。

`fade_start_abs_position_rad` 到 `fade_full_abs_position_rad` 定义零位附近的平滑
渐入区，避免补偿把机械臂从模型零位主动推开。某个固定 A/B 点的额外补偿只能
留在 `WIT_commissioning/config/commissioning.yaml` 对应测试工具中，不能伪装
成全局零偏。

## 五、修改控制/零位参数后的构建

```bash
cd /home/baitian/WIT_rebot
cmake --build build/cpp-pinocchio-fresh --parallel 2
ctest --test-dir build/cpp-pinocchio-fresh --output-on-failure
```

CMake 会重新运行 `WIT_runtime/cmake/generate_wit_profile.py`，把机器人、零位、
MIT、POS_VEL、重力和安全 YAML 生成到 C++ profile。不要手工修改 build 目录中
生成的 `wit_profile.cpp`。

仅修改相机 YAML、标定结果或 commissioning 的轨迹时间时不需要重新编译，重启
相应程序即可。

## 六、安全验证顺序

1. 先检查 YAML 数组均为 J1～J6 六个值，单位正确。
2. 离线重新编译并运行测试。
3. 用 `witd --probe-disabled` 确认通信，探测不会使能电机。
4. 单关节、低速度、小范围验证方向和稳定性。
5. 再做双向往返，分别看绝对误差、重复定位误差、峰值速度和温度。
6. 最后才运行整机轨迹或自动手眼标定。

失控、反馈超时或异常噪声时立即停止；不要通过放宽 `safety.yaml` 掩盖控制问题。
