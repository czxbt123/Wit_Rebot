# WIT Commissioning Console

这里保存面向普通用户的稳定终端入口。Python只负责读取统一配置、显示菜单并启动
C++ `witd`；实时控制、硬件通信和安全状态机仍由C++执行。

## 重力补偿

```bash
python WIT_commissioning/console/gravity_console.py
```

## 正逆运动学与实机运动

```bash
python WIT_commissioning/console/kinematics_console.py
```

自动调参、标定和专项实机测试不属于稳定交互入口，统一放在相邻的
`tuning/`、`checks/` 和 `records/` 中。
