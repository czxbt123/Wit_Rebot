# Controller profiles

保存经过验证的控制器参数集，例如重力补偿、柔顺拖动和轨迹控制参数。
实验过程数据放在 `WIT_commissioning`，只有审核后的参数才能进入这里。

- `motor_defaults.yaml`：上位机显示和人工写入的建议起点，不自动写电机。
- `gravity.yaml`：六轴重力控制参数和力矩限制。
- `safety.yaml`：运行时温度、速度和边界容差。

这些文件是控制参数的唯一真源。CMake 构建时由
`WIT_runtime/tools/generate_wit_profile.py` 将审核后的 YAML 生成 C++ profile；
`WIT_control/platform/control.yaml` 只选择实现，不复制这里的任何数值。
