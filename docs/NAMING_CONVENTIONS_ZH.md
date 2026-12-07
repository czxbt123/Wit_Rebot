# WIT reBot 命名规范

本仓库对当前高扭矩版本采用一套固定名称，避免产品名、电机厂商名和 ROS 包名互相混用。

| 使用位置 | 固定名称 | 示例 |
|---|---|---|
| 文件、目录、界面和文档标题 | `Wit_Rebot_HT` | `WIT_commissioning/demos/Wit_Rebot_HT/` |
| Python/C++/YAML 产品 ID | `wit_rebot_ht_v1` | `--product wit_rebot_ht_v1` |
| 根配置产品 Profile | `WIT_REBOT_HT_V1` | `configs/active.yaml` |
| ROS 2 包和内部符号 | `wit_rebot_ht_*` | `wit_rebot_ht_moveit_config` |
| URDF/SRDF 机器人名 | `wit_rebot_ht_description` | MoveIt 配置 |
| 日志实例目录 | `wit_rebot_ht` | `logs/witd/wit_rebot_ht/` |

## 供应商名称的边界

`Panthera-HT` 和 `high_torque` 只描述电机供应商、通信协议、SDK、上游仓库或原始 CAD
文件，不再作为 WIT 产品、Demo、ROS 包、仿真产品或日志实例的名称。供应商适配代码继续放在
`configs/vendors/high_torque/`、`WIT_core/src/vendors/high_torque/` 等明确边界内。

原始包名、仓库地址和 SDK API 名必须保持原样，以便追溯来源；它们不代表本项目公开产品名。

## 新增模块规则

1. 新 Demo 文件继续使用 `NN_Wit_rebot_功能.py`，HT 专属 Demo 放在
   `WIT_commissioning/demos/Wit_Rebot_HT/`。
2. 新 ROS 包必须使用 `wit_rebot_ht_` 前缀，不能重新引入供应商名包。
3. 新仿真注册表统一登记 `wit_rebot_ht_v1`，MuJoCo、Gazebo、Isaac Sim 和 ROS 2
   共用同一个 ID。
4. 供应商差异通过 `motor_vendor`、`motor_variant` 和后端适配层表达，不复制一套业务 Demo。
5. 提交前运行 `pytest -q WIT_ros2/tests/test_naming_conventions.py`。

## 旧名称迁移

旧的产品 ID 和 ROS 包名不再提供隐式别名。这样配置错误会在启动或构建阶段立即暴露，避免
日志和运行时悄悄落入两套命名。外部脚本应一次性迁移到本页列出的固定名称。
