# WIT configuration

- `robots/`：机器人产品事实，例如拓扑、型号、限位、传动比和 URDF。
- `calibrations/`：某台机械臂的方向、零偏和人工验证的电机参数。
- `controllers/`：算法参数、增益、比例、力矩和安全上限。
- `deployments/`：COM/tty、波特率、频率、日志路径和本机差异。

公共参数只在这里定义一次。根 `platform/active.yaml` 负责选择和组合这些配置；
包内 `platform/` 只声明本包的实现与后端，不能复制参数字段。
