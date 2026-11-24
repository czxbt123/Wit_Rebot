# WIT configuration

- `robots/`：机器人产品事实，例如拓扑、型号、限位、传动比和 URDF。
- `calibrations/`：某台机械臂的方向、零偏和人工验证的电机参数。
- `controllers/`：算法参数、增益、比例、力矩和安全上限。
- `payloads/`：末端工具、相机和抓取物的质量、质心与惯量。
- `deployments/`：COM/tty、波特率、频率、日志路径和本机差异。

公共参数只在这里定义一次。`active.yaml` 负责选择当前机器人、
标定、控制器、固定负载、部署和 Commissioning 配置；各包不再维护重复的
`platform/` 声明。

当前产品只由 `active.yaml` 决定。切换产品时应同时选择对应的 robot、
calibration、controllers、payload 和 deployment；
`active.panthera_ht.example.yaml` 可作为 Panthera-HT 配置模板。

配置分层和生效链路见
[`docs/ARCHITECTURE_ZH.md`](../docs/ARCHITECTURE_ZH.md)，控制器字段见
[`controllers/README.md`](controllers/README.md)。
