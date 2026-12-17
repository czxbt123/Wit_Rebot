# WIT_gazebo 修改记录

## 2026-12-16

Gazebo 启动器原来固定使用一个构建目录。现在读取活动部署指定的 witd，发现产品不符时停止。

验证时检查 ROS 包前缀、Launch 和共享 Xacro 的资源路径。
