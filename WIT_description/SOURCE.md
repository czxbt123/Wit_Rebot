# DM B601 model source

- Product: Seeed reBot Arm B601-DM
- Upstream: https://github.com/Seeed-Projects/reBotArm_control_py
- Upstream path: `urdf/DM`
- Imported commit: `6415d43130d1e143c70dc106096a857ac5556f81`
- Imported URDF: `urdf/ReBot_Arm_DM.urdf`
- License: see `LICENSE-CERN-OHL-W-2.0.txt`

J1--J3 使用 J4340P，J4--J7 使用 J4310。电机 ID、反馈 ID、量程和实例标定
统一维护在根目录 `configs/`，部署与控制器必须在实机验证后才能解除保护。

# HighTorque Panthera-HT runtime model source

- Upstream: https://github.com/HighTorque-Robotics/Panthera-HT_Host
- Reviewed commit: `7489856aa0c6a64cfc3bc5f50100a5c257fd4c8d`
- Dynamics source: `panthera_python/Panthera-HT_description/urdf/Panthera-HT_description_follower.urdf`
- Visual source: `panthera_python/Panthera-HT_description/urdf/Panthera-HT_description_with_finger.urdf`
- Imported meshes: `base_link.STL`, `link1.STL` ... `link6.STL`,
  `L_finger.STL`, `R_finger.STL`
- Local model: `urdf/Panthera_HT_kinematics.urdf`
- License: the upstream MIT notice is in the URDF header.

本地版的关节变换和惯量与官方 Web 重力补偿使用的 canonical follower URDF
保持一致；其中 `link6` 已包含厂家建模的末端工具/夹爪惯量。官方 STL 只作为
`visual` 使用，不参与质量、惯量、重力或控制计算。左右夹指以闭合状态固定显示，
J7 夹爪传动完成标定后再升级为可动可视关节。

> 注意：厂家仓库并非共用一份实时同步的 URDF。当前 Host Web 内置的 follower
> 模型、C++ SDK 的 follower 模型，以及 Python SDK 的 V1.1.0 可选夹爪模型在
> 末端连杆、质量和惯量上均有差异。WIT 的 `PANTHERA_HT_V1` 明确以 Host Web
> 重力补偿实际加载的模型为基准，不能把其他版本的惯量局部拼接进来。
