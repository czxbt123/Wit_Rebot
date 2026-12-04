# MuJoCo 动作测试例程

## 推荐：单终端交互运行

```bash
cd /path/to/WIT_rebot
PYTHONPATH=WIT_mujoco python3 -m wit_mujoco
```

程序默认直接使用Panthera-HT 版本，只提示选择动作编号，不再显示电机版本菜单。动作完成后输入 `q`，机械臂和场景复位并返回动作菜单；按 `Ctrl+C` 才会关闭MuJoCo并退出。下面的两终端方式保留给开发和单独调试动作脚本使用；脚本仍可用 `--product` 显式指定已有产品。

选择“单关节位置测试”时，菜单会继续要求选择 `joint1～joint6` 并输入目标角度；选择“单关节正弦运动”时，会继续要求选择关节、中心角度和摆动幅度。交互菜单使用角度制（°），并按照当前电机版本的关节范围校验；底层脚本接口仍使用弧度。

动作脚本不会创建新的MuJoCo。正确用法是先在终端1打开唯一的机械臂仿真和本机控制服务，再在终端2运行一个或多个动作脚本。动作结束后窗口继续运行，状态不会丢失。

> `dm_rebot_v1` 与 `panthera_ht_rebot_v1` 用于区分同一套动作接口下的电机配置版本：前者是达妙电机版本，后者是Panthera-HT 版本。动作脚本共用，不按电机品牌复制两套；各版本的关节方向、目标值和执行器限制由产品配置与动作YAML处理。

## 第一步：启动机械臂MuJoCo

从仓库根目录 `/path/to/WIT_rebot` 执行。

```bash
# 达妙电机版本
PYTHONPATH=WIT_mujoco python3 -m wit_mujoco serve \
  --product dm_rebot_v1

# 或Panthera-HT 版本
PYTHONPATH=WIT_mujoco python3 -m wit_mujoco serve \
  --product panthera_ht_rebot_v1
```

服务默认只监听本机 `127.0.0.1:8765`。保持该终端和MuJoCo窗口开启。

## 第二步：在另一个终端运行动作

```bash
cd /path/to/WIT_rebot

# Home姿态
PYTHONPATH=WIT_mujoco python3 WIT_mujoco/examples/actions/01_Wit_rebot_home_pose.py

# 单关节测试
PYTHONPATH=WIT_mujoco python3 WIT_mujoco/examples/actions/02_Wit_rebot_single_joint_step.py \
  --joint joint2 --target 0.4

# 正弦运动
PYTHONPATH=WIT_mujoco python3 WIT_mujoco/examples/actions/03_Wit_rebot_joint_sine.py \
  --joint joint1 --amplitude 0.3 --frequency 0.2

# 多点关节轨迹
PYTHONPATH=WIT_mujoco python3 WIT_mujoco/examples/actions/04_Wit_rebot_joint_sequence.py

# 重力补偿对比
PYTHONPATH=WIT_mujoco python3 WIT_mujoco/examples/actions/05_Wit_rebot_gravity_compensation.py

# 方块接触测试
PYTHONPATH=WIT_mujoco python3 WIT_mujoco/examples/actions/06_Wit_rebot_contact_test.py
```

脚本会自动识别当前服务中的电机版本。可增加 `--product dm_rebot_v1` 或 `--product panthera_ht_rebot_v1` 进行强制核对，防止连接到错误版本。

## 文件职责

| 文件 | 功能 |
|---|---|
| `01_Wit_rebot_home_pose.py` | 平滑移动到对应产品的Home姿态 |
| `02_Wit_rebot_single_joint_step.py` | 单关节目标位置测试 |
| `03_Wit_rebot_joint_sine.py` | 单关节连续正弦运动 |
| `04_Wit_rebot_joint_sequence.py` | 执行YAML多点关节轨迹 |
| `05_Wit_rebot_gravity_compensation.py` | 在同一仿真中对比有无重力补偿 |
| `06_Wit_rebot_contact_test.py` | 释放红色方块并验证工作台接触 |

动作参数位于 `WIT_mujoco/config/actions/`。通信只使用Python标准库TCP，并且默认只绑定回环地址，不访问真实硬件。
