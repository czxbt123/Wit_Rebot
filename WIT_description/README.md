# WIT robot descriptions

当前只保留 Seeed reBot Arm B601-DM 的机械描述：

```text
WIT_description/
├── urdf/ReBot_Arm_DM.urdf
├── meshes/
├── SOURCE.md
└── LICENSE-CERN-OHL-W-2.0.txt
```

Pinocchio、Web、ROS2 和仿真应引用同一份 URDF，不复制模型。产品和电机协议
信息位于 `configs/robots/dm_rebot_v1.yaml`，不写入 URDF。
