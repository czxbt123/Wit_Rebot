# WIT robot descriptions

从仓库根目录运行 `./Wit_Rebot_setup.sh runtime`，可加 `--check` 仅检查环境。参见[修改记录](CHANGELOG.md)。

当前统一维护 DM 与 Panthera-HT 两套产品机械描述：

```text
WIT_description/
├── urdf/Wit_Rebot_DM.urdf
├── urdf/Wit_Rebot_HT.urdf       # HT 运动学与重力补偿
├── urdf/Wit_Rebot_HT.xacro      # HT ROS 2 / MoveIt
├── meshes/                     # DM模型资产
├── meshes/Wit_Rebot_HT/cad2/    # Wit_Rebot_HT CAD 几何
├── simulation_model.py         # 生成仿真附件几何和惯量
└── LICENSE-CERN-OHL-W-2.0.txt
```

Pinocchio、Web、ROS2 和仿真应通过当前 robot profile 引用对应的同一份 URDF，
不在各模块复制模型。产品和电机协议信息位于 `configs/robots/`，不写入 URDF。

HT 配件在 [Wit_Rebot_HT_accessories.yaml](urdf/Wit_Rebot_HT_accessories.yaml) 设置。
日常修改文件顶部的配件开关和相机型号。质量、质心、惯量和网格路径集中在同一文件的
`camera_profiles` 和 `parts`。
装上相机时设置 `camera.enabled: 1`，再选择 `camera.model: gemini_pro_plus`
（实测 63 g）、`camera.model: realsense_d405`（HT 官方相机和支架总成 80 g）或
`camera.model: gemini_305`（当前相机和临时支架总成 100 g）。每个相机档案同时保存
视觉后端目录和动力学负载，因此视觉 Demo、重力补偿、POS_VEL 与 MIT 使用同一个选择。
拆下整套相机时设为 `0`。修改后重新启动重力补偿、MeshCat 或 ROS 2。
网格、在腕部的安装位置和负载参数随型号切换。质量参数填写为千克。
`finger_rings.enabled: 1` 同时安装左右两只指环，总质量 25.5 g。
`handle.enabled: 1` 安装腕部下方的长握把，参考质量 60 g。
两项独立设置，默认均为 `0`。左右指环随夹指开合，握把固定在腕部。
实机六轴重力补偿按闭合夹指位姿合并选装负载。
通过项目入口启动 MuJoCo 或 Isaac 时，程序会读取同一份配件配置。Isaac 将转换结果缓存在
`build/isaac_ht/`。直接打开原始 XML 或 USD 只能看到原始装配。Gemini 305 暂用 D405
外形，惯量是估计值。更换相机或支架后应重新核对模型和标定。

## WIT description boundary

本目录保存机械结构的权威描述，供 Pinocchio、ROS2、Web、MuJoCo 和
Isaac Sim 共用。MJCF、USD 和 glTF 应从这里转换生成，不应人工维护多份
关节拓扑。

`urdf/` 与 `meshes/` 是仓库内唯一机械描述副本。WIT与DM产品分别使用独立URDF；
几何完全相同时共享同一套mesh，避免维护重复二进制资源。其他包通过根机器人配置
引用这里，生成的 MJCF、USD、glTF 或 Web 资源不得反向成为事实来源。

## DM B601 model source

- Product: Seeed reBot Arm B601-DM
- Upstream: https://github.com/Seeed-Projects/reBotArm_control_py
- Upstream path: `urdf/DM`
- Imported commit: `6415d43130d1e143c70dc106096a857ac5556f81`
- Local URDF: `urdf/Wit_Rebot_DM.urdf`
- License: see `LICENSE-CERN-OHL-W-2.0.txt`

J1--J3 使用 J4340P，J4--J7 使用 J4310。电机 ID、反馈 ID、量程和实例标定
统一维护在根目录 `configs/`，部署与控制器必须在实机验证后才能解除保护。

## Wit_Rebot_HT 模型
本机采用 2026-12-04 SolidWorks 导出的供应商原始包 `Panthera-HT-2.zip`。其中 `base_link`（629.22454 g）和 `link3`（669.17784 g）的质量、局部质心及质心惯量取自 12 月 3 日实机测试包 `Panthera-HT_URDF_2026-12-03.zip` 内的 `Panthera_HT_kinematics.urdf`。
源包 SHA-256 为 `f642fc2774756b32d2b75bfeb5b02d8eccf3981ffe9332d13c4540c775931f09`。
运行模型在 `urdf/Wit_Rebot_HT.urdf`，同版几何分件在 `meshes/Wit_Rebot_HT/cad2/`。
六个转动关节使用 CAD 原点和轴向，软件限位沿用机器人配置。
J7 电机、滑轨和夹指的总质量已计入 link6（436.53 g）。六轴实时模型将夹指固定显示在闭合位置。
夹爪开度的零点由 CAD 两个夹指内表面确定，指尖中心距 link6 原点 172.681 mm。

相机总成固定在 `camera_link`。Gemini Pro Plus 使用实测质量 63 g，
质心和惯量沿用 CAD 在该坐标系下的估计值。实机补偿与 ROS 模型都通过
`urdf/Wit_Rebot_HT_accessories.yaml` 读取相机配置，每份动力学模型只计入一次。

D405 和支架总成来自 [HighTorque Python SDK V1.1.0 的 follower URDF](https://github.com/HighTorque-Robotics/Panthera-HT_SDK/blob/c3c2831ea7f3779d5f5d4fce562440b5731aed44/panthera_python/Panthera-HT_description_V1.1.0/urdf/Panthera-HT_description_V1.1.0_follower.urdf#L259-L283)。
相机和支架总质量按 80 g 计，质心和惯量沿用原有 CAD 估计值。
官方 `meshes/stl/camera_link.STL` 先按 SDK 的相机安装位姿转换到 WIT 的 `camera_link` 坐标系。
转换后的网格及 MIT 许可位于 `meshes/Wit_Rebot_HT/accessories/`。
显示网格按 SDK 的 `meshes/visual/camera_link.glb` 分成银色机身和黑色前盖及支架，使用同一安装变换。
为对齐 WIT 腕部的安装面，D405 总成的显示网格、碰撞网格和简化碰撞盒均已沿
`link6` 的 +X 方向平移 1.63 mm。J6 输出法兰归入 `link6`，零位装配位置不变。
这一修正仅作用于模型几何，不要在相机坐标变换、手眼外参或抓取 TCP 上重复加偏移。
Gemini 305 在取得专用支架 CAD 前沿用独立的 `gemini_305_placeholder.stl` 占位网格。

可选装的指环和长握把来自 [HT 官方总装 STEP](https://github.com/HighTorque-Robotics/Panthera-HT_Model/blob/0d81e76ccad34c7587c810b9410076606d1ece12/2_STEP/Panthera-HT.STEP)
中的 `gripper_connect_L`、`gripper_connect_R` 和 `Gripper_Connect_F`。
指环对照 SDK V1.1.0 左右夹指的轮廓定位。长握把的总装变换通过官方 D405 支架参考面对齐到 WIT 腕部。
指环总质量为实测 25.5 g，按两侧各 12.75 g 分配。长握把采用说明中的参考值 60 g。
质心和惯量按 CAD 实体与均匀密度计算，参数位于 `urdf/Wit_Rebot_HT_accessories.yaml` 的 `parts`。
实机重力补偿用六轴模型的闭合夹指坐标合并选装负载，ROS 2 模型中的指环随相应夹指运动。

ROS/MoveIt 使用同一批网格和可动夹指。MuJoCo 的 MJCF 与 Isaac 的 USD 是同版物理仿真格式。
CAD 只提供夹爪总成的整体惯量。物理仿真按夹指几何和等效密度 1050 kg/m³ 估算每侧移动部分，
按平行轴定理从总成扣除，保证在 CAD 导出开度下还原给定的质量、质心和惯量。
Isaac 的网格和物理关节可通过 `WIT_isaac_sim/tools/convert_Wit_Rebot_HT_visuals.py` 从 MJCF 和 STL 再生成。

底座黑罩和补装螺钉的来源、安装面与朝向见[补装孔位表](#wit_rebot_ht-补装孔位)。

## Wit_Rebot_HT 补装孔位

坐标为所属 link 的局部坐标，单位 mm。方向从孔内指向螺钉头。表中只列项目补装的可视网格，CAD 自带的紧固件保留在原网格内。小沉头按孔径适配，尺寸未按实物核验。

| Link | 类型 | 安装面孔心 (x, y, z) | 朝外方向 |
| --- | --- | --- | --- |
| link2 | CAD 同侧相邻螺钉 | -282.988, -32.750, -22.983 | 0, -1, 0 |
| link2 | CAD 同侧相邻螺钉 | -237.026, -32.750, -22.983 | 0, -1, 0 |
| link2 | CAD 同侧相邻螺钉 | -22.988, -32.750, -22.983 | 0, -1, 0 |
| link2 | CAD 同侧相邻螺钉 | 22.974, -32.750, -22.983 | 0, -1, 0 |
| link3 | 侧板沉头 | 210.555, -28.750, 79.445 | 0, -1, 0 |
| link4 | 沉头 | -11.691, -37.650, 6.750 | 0, -1, 0 |
| link4 | 沉头 | 0.000, -37.650, -13.500 | 0, -1, 0 |
| link4 | 沉头 | 11.691, -37.650, 6.750 | 0, -1, 0 |
| link4 | 沉头 | 16.500, 37.650, 0.000 | 0, 1, 0 |
| link4 | 沉头 | 8.250, 37.650, 14.289 | 0, 1, 0 |
| link4 | 沉头 | -8.250, 37.650, 14.289 | 0, 1, 0 |
| link4 | 沉头 | -16.500, 37.650, 0.000 | 0, 1, 0 |
| link4 | 沉头 | -8.250, 37.650, -14.289 | 0, 1, 0 |
| link4 | 沉头 | 8.250, 37.650, -14.289 | 0, 1, 0 |
| link4 | 小沉头（外形近似） | 50.786, -13.960, 34.989 | 0, 0, -1 |
| link4 | 小沉头（外形近似） | 56.040, 19.214, 34.989 | 0, 0, -1 |
| link4 | 小沉头（外形近似） | 83.960, -19.214, 34.989 | 0, 0, -1 |
| link4 | 小沉头（外形近似） | 89.214, 13.960, 34.989 | 0, 0, -1 |
| link4 | 内侧压板沉头 | 27.507, 28.649, 24.989 | 0, -1, 0 |
| link4 | 内侧压板沉头 | 40.507, 28.649, 24.989 | 0, -1, 0 |
| link5 | 沉头 | -10.392, -6.000, -5.500 | 0, 0, -1 |
| link5 | 沉头 | 10.392, -6.000, -5.500 | 0, 0, -1 |
| link5 | 沉头 | 0.000, 12.000, -5.500 | 0, 0, -1 |
| link5 | 沉头 | -23.150, -13.960, -18.286 | -1, 0, 0 |
| link5 | 沉头 | -23.150, 13.960, -18.286 | -1, 0, 0 |
| link5 | 沉头 | -23.150, -19.214, -23.540 | -1, 0, 0 |
| link5 | 沉头 | -23.150, 19.214, -23.540 | -1, 0, 0 |
| link5 | 圆柱头 | -22.950, -19.214, -51.460 | -1, 0, 0 |
| link5 | 圆柱头 | -22.950, 19.214, -51.460 | -1, 0, 0 |
| link5 | 圆柱头 | -22.950, -13.960, -56.714 | -1, 0, 0 |
| link5 | 圆柱头 | -22.950, 13.960, -56.714 | -1, 0, 0 |

黑色底罩使用上一版底罩网格，按底板固定孔整体沿 base_link 的 Y 轴平移 −0.82568 mm。其碰撞边界随外形更新。补装螺钉只参与显示；模型质量、质心与惯量采用已确认的 CAD 数据。
