# WIT description boundary

本目录保存机械结构的权威描述，供 Pinocchio、ROS2、Web、MuJoCo 和
Isaac Sim 共用。MJCF、USD 和 glTF 应从这里转换生成，不应人工维护多份
关节拓扑。

`urdf/` 与 `meshes/` 是仓库内唯一机械描述副本。WIT与DM产品分别使用独立URDF；
几何完全相同时共享同一套mesh，避免维护重复二进制资源。其他包通过根机器人配置
引用这里，生成的 MJCF、USD、glTF 或 Web 资源不得反向成为事实来源。
