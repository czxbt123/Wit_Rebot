# WIT robot descriptions

当前统一维护 DM 与 Panthera-HT 两套产品机械描述：

```text
WIT_description/
├── urdf/ReBot_Arm_DM.urdf
├── urdf/Panthera_HT_kinematics.urdf
├── meshes/                     # DM模型资产
├── meshes/panthera_ht/         # HT官方可视网格
├── SOURCE.md
└── LICENSE-CERN-OHL-W-2.0.txt
```

Pinocchio、Web、ROS2 和仿真应通过当前 robot profile 引用对应的同一份 URDF，
不在各模块复制模型。产品和电机协议信息位于 `configs/robots/`，不写入 URDF。
