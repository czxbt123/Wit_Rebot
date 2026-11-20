# Controller profiles

保存经过验证的控制器参数集，例如重力补偿、柔顺拖动和轨迹控制参数。
实验过程数据放在 `WIT_commissioning`，只有审核后的参数才能进入这里。

- `motor_defaults.yaml`：上位机显示和人工写入的建议起点，不自动写电机。
- `posvel.yaml`：所有C++ Runtime POS_VEL命令共用的零位渐隐位置补偿。
- `gravity.yaml`：六轴重力控制参数和力矩限制。
- `mit.yaml`：默认MIT轨迹增益、重力比例和方向相关力矩补偿。
- `friction.yaml`：经过辨识后才能启用的平滑摩擦前馈参数。
- `safety.yaml`：运行时温度、速度和边界容差。

这些文件是控制参数的唯一真源。CMake 构建时由
`WIT_runtime/cmake/generate_wit_profile.py` 将审核后的 YAML 生成 C++ profile。
`WIT_control` 固定构建C++算法，Pinocchio模型由上层组合，不另存一份实现声明。
