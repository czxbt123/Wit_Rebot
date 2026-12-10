# WIT robot descriptions

当前统一维护 DM 与 Panthera-HT 两套产品机械描述：

```text
WIT_description/
├── urdf/Wit_Rebot_DM.urdf
├── urdf/Wit_Rebot_HT.urdf       # HT 运动学与重力补偿
├── urdf/Wit_Rebot_HT.xacro      # HT ROS 2 / MoveIt
├── meshes/                     # DM模型资产
├── meshes/Wit_Rebot_HT/cad2/    # Wit_Rebot_HT CAD 几何
├── SOURCE.md
└── LICENSE-CERN-OHL-W-2.0.txt
```

Pinocchio、Web、ROS2 和仿真应通过当前 robot profile 引用对应的同一份 URDF，
不在各模块复制模型。产品和电机协议信息位于 `configs/robots/`，不写入 URDF。

HT 配件事实保存在 [Wit_Rebot_HT_accessories.yaml](urdf/Wit_Rebot_HT_accessories.yaml)，
某台机械臂实际安装状态只在 `configs/instances/Wit_Rebot_HT_local.yaml` 设置。
Web、SDK、Runtime、Pinocchio 和 ROS 2 共用这一实例选择；无需修改 URDF/Xacro。
质量、质心、惯量和网格路径集中在配件事实文件的 `camera_profiles` 和 `parts`。
装上相机时设置 `camera.enabled: true`，再选择 `camera.model: gemini_pro_plus`
（实测 63 g）或 `camera.model: realsense_d405`（HT 官方相机和支架总成 80 g）。
拆下整套相机时设为 `false`。修改后重新连接 Runtime、MeshCat 或 ROS 2。
网格、在腕部的安装位置和负载参数随型号切换。质量参数填写为千克。
`finger_rings.enabled: true` 同时安装左右两只指环，总质量 25.5 g。
`handle.enabled: true` 安装腕部下方的长握把，参考质量 60 g。
两项独立设置，默认均为 `false`。左右指环随夹指开合，握把固定在腕部。
实机六轴重力补偿按闭合夹指位姿合并选装负载。
MuJoCo 和 Isaac 的静态模型当前使用 63 g 的 Gemini Pro Plus，采用无指环和无握把的装配。
