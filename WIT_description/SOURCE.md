# DM B601 model source

- Product: Seeed reBot Arm B601-DM
- Upstream: https://github.com/Seeed-Projects/reBotArm_control_py
- Upstream path: `urdf/DM`
- Imported commit: `6415d43130d1e143c70dc106096a857ac5556f81`
- Local URDF: `urdf/Wit_Rebot_DM.urdf`
- License: see `LICENSE-CERN-OHL-W-2.0.txt`

J1--J3 使用 J4340P，J4--J7 使用 J4310。电机 ID、反馈 ID、量程和实例标定
统一维护在根目录 `configs/`，部署与控制器必须在实机验证后才能解除保护。

# Wit_Rebot_HT 模型
本机采用 2026-12-04 SolidWorks 导出的供应商原始包 `Panthera-HT-2.zip`。其中 `base_link`（629.22454 g）和 `link3`（669.17784 g）的质量、局部质心及质心惯量取自 12 月 3 日实机测试包 `Panthera-HT_URDF_2026-12-03.zip` 内的 `Panthera_HT_kinematics.urdf`。
源包 SHA-256 为 `f642fc2774756b32d2b75bfeb5b02d8eccf3981ffe9332d13c4540c775931f09`。
运行模型在 `urdf/Wit_Rebot_HT.urdf`，同版几何分件在 `meshes/Wit_Rebot_HT/cad2/`。
六个转动关节使用 CAD 原点和轴向，软件限位沿用机器人配置。
J7 电机、滑轨和夹指的总质量已计入 link6（436.53 g）。六轴实时模型将夹指固定显示在闭合位置。
夹爪开度的零点由 CAD 两个夹指内表面确定，指尖中心距 link6 原点 172.681 mm。

相机和支架固定在 `camera_link`。实机重力补偿从活动配置选中的
`configs/payloads/Wit_Rebot_HT_camera_cad.yaml` 加载一次 72.33 g。
质心、惯量分量在新版 CAD 相机坐标系表达。拆掉相机后，重力补偿使用
`configs/payloads/empty_tool.yaml`；ROS 模型可用 `with_camera:=false` 展开。

ROS/MoveIt 使用同一批网格和可动夹指。MuJoCo 的 MJCF 与 Isaac 的 USD 是同版物理仿真格式。
CAD 只提供夹爪总成的整体惯量。物理仿真按夹指几何和等效密度 1050 kg/m³ 估算每侧移动部分，
按平行轴定理从总成扣除，保证在 CAD 导出开度下还原给定的质量、质心和惯量。
Isaac 的网格和物理关节可通过 `WIT_isaac_sim/tools/convert_Wit_Rebot_HT_visuals.py` 从 MJCF 和 STL 再生成。

底座黑罩和补装螺钉的来源、安装面与朝向见[补装孔位表](Wit_Rebot_HT_FASTENER_LOCATIONS_ZH.md)。
