# WIT Pinocchio

本包只负责模型计算，不打开串口或发送电机帧。Python 提供参考算法，C++ 提供
生产链路使用的重力、FK/IK、Jacobian 和动力学实现。

机器人事实来自 `../configs/robots/dm_rebot_v1.yaml`，模型来自
`../WIT_description/urdf/ReBot_Arm_DM.urdf`。实机硬件由 `WIT_runtime/witd`
独占，MeshCat 位于独立的 `WIT_visualization` 包。
