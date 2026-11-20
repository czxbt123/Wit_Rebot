# DM B601 model source

- Product: Seeed reBot Arm B601-DM
- Upstream: https://github.com/Seeed-Projects/reBotArm_control_py
- Upstream path: `urdf/DM`
- Imported commit: `6415d43130d1e143c70dc106096a857ac5556f81`
- Imported URDF: `urdf/ReBot_Arm_DM.urdf`
- License: see `LICENSE-CERN-OHL-W-2.0.txt`

J1--J3 使用 J4340P，J4--J7 使用 J4310。电机 ID、反馈 ID、量程和实例标定
统一维护在根目录 `configs/`，部署与控制器必须在实机验证后才能解除保护。
