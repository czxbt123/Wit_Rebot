# WIT_lerobot 修改记录

## 2026-12-17 · HT J4 限位

未覆盖默认值时主从臂仍会使用旧的对称限位。两端 J4 默认范围同步为 −120°～+90°。用 `grep -nE "2.094395|1.570796" WIT_lerobot/panthera_lerobot/src/wit_panthera_lerobot/panthera_{leader,follower}.py` 可复核。已静态检查默认列表，未运行遥操作。未做实机验证。

## 2026-12-16

旧脚本只创建环境。统一安装命令还会安装本地适配包、LeRobot 0.7.0 和测试依赖。

验证时在隔离的 Python 3.12 环境运行双臂模拟 RPC 测试，确认退出时关闭两个会话。
