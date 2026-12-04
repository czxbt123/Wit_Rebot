# WIT robot descriptions

当前统一维护 DM 与 Panthera-HT 两套产品机械描述：

```text
WIT_description/
├── urdf/Wit_Rebot_DM.urdf
├── urdf/Wit_Rebot_HT.urdf       # HT 运动学与重力补偿
├── urdf/Wit_Rebot_HT.xacro      # HT ROS 2 / MoveIt
├── meshes/                     # DM模型资产
├── meshes/Wit_Rebot_HT/cad2/    # Panthera-HT-2 CAD 几何
├── SOURCE.md
└── LICENSE-CERN-OHL-W-2.0.txt
```

Pinocchio、Web、ROS2 和仿真应通过当前 robot profile 引用对应的同一份 URDF，
不在各模块复制模型。产品和电机协议信息位于 `configs/robots/`，不写入 URDF。
