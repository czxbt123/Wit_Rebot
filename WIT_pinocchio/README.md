# WIT Pinocchio

从仓库根目录运行 `./Wit_Rebot_setup.sh runtime`，可加 `--check` 仅检查环境。参见[修改记录](CHANGELOG.md)。

本包只负责模型计算，不打开串口或发送电机帧。Python 提供参考算法，C++ 提供
生产链路使用的统一模型实现：

- FK、IK 和公开 Jacobian；
- 重力项 `g(q)`；
- 质量矩阵 `M(q)` 与惯性项 `M(q)qdd`；
- Coriolis 矩阵 `C(q,qd)` 与向量 `C(q,qd)qd`；
- 非线性项 `C(q,qd)qd + g(q)`；
- RNEA 逆动力学 `M(q)qdd + C(q,qd)qd + g(q)`；
- 可选末端刚性负载参数。

这里没有“DM 运动学”和“HT 运动学”两份算法。产品通过各自 URDF、受控关节名、
零点/方向映射和负载参数构造同一套 Pinocchio 实现：

- DM：`../WIT_description/urdf/Wit_Rebot_DM.urdf`；
- Panthera-HT：`../WIT_description/urdf/Wit_Rebot_HT.urdf`。

机器人事实来自 `../configs/robots/`，实机硬件由 `WIT_runtime/witd` 独占，
MeshCat 位于独立的 `WIT_visualization` 包。任何电机协议和厂家 SDK 都不得进入本包。
