# WIT_control 修改记录

## 2026-12-17

Release 构建定义了 `NDEBUG`，导致 CTest 可能跳过断言，甚至跳过写在断言里的估计器更新。
现仅为本模块的 C++ 测试目标恢复断言。重力锁定测试按实际的最短保持时间输入位置变化，
末端微调测试同时核对原始输出和执行器限幅后的输出。未调整运动增益或保护阈值。

恢复断言后发现，递推最小二乘法估计负载时，回归向量尚未填完就与协方差矩阵相乘，
漏掉非对角项，导致多轴样本的质量和质心估计无法正常收敛。现在先填满四维向量，
再计算增益。整帧通过数值检查后才提交参数和协方差。新增第二行溢出时整帧回滚的测试，
并保留 300 组无噪声输入的收敛精度及异常力矩拒绝检查。

在仓库根运行 `python tools/build_runtime.py`，再运行
`ctest --test-dir build/wit-rebot-ht-check -R 'wit_control_test|wit_cartesian_endpoint_trim_test|wit_payload_estimator_test' --output-on-failure`。
上述三项离线测试均通过，未做实机负载辨识。

## 2026-12-16

控制参数仍由产品配置提供。本轮将涉及控制的构建、回归和诊断入口统一到 runtime，控制律和限值保持原值。

验证时核对 CTest 的 PD 重力、轨迹和限加加速度用例。
