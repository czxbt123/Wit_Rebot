# WIT configuration

- `robots/`：机器人产品事实，例如拓扑、型号、限位、传动比和 URDF。
- `calibrations/`：某台机械臂的方向、零偏和人工验证的电机参数。
- `controllers/`：算法参数、增益、比例、力矩和安全上限。
- `payloads/`：末端工具、相机和抓取物的质量、质心与惯量。
- `deployments/`：COM/tty、波特率、频率、日志路径和本机差异。

公共参数只在这里定义一次。`active.yaml` 负责选择当前机器人、
标定、控制器、部署和 Commissioning 配置；各包不再维护重复的
`platform/` 声明。

各参数的生效链路、是否需要重新编译以及安全验证顺序见
[`docs/PARAMETER_TUNING_ZH.md`](../docs/PARAMETER_TUNING_ZH.md)。
