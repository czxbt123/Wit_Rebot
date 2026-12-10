# Wit_Rebot_HT 相机与末端配件配置

> 适用产品：Wit_Rebot_HT
> 日常配置入口：`configs/instances/Wit_Rebot_HT_local.yaml`
> 产品参数入口：`WIT_description/urdf/Wit_Rebot_HT_accessories.yaml`
> 支持配件：Gemini Pro Plus、RealSense D405、夹爪指环、腕部握把

Wit_Rebot_HT 使用“实例选择 + 产品参数”两层配置管理末端配件。安装或拆除相机、
指环和握把时，只修改实例 YAML 的开关并重新启动相关程序，不需要手工删除 URDF
内容，也不需要像高擎官方示例那样取消 `camera_link`、`camera_joint` 的代码注释。

> **安全提示**
> 配置必须与实物安装状态一致。错误的相机型号、质量或配件开关会影响重力补偿、
> 动力学计算和碰撞检测。修改后应先检查仿真模型，再运行实机。

---

## 1. 我们与高擎官方教程的区别

高擎官方示例通过注释或取消注释 URDF 中的相机节点，控制 RealSense D405 是否
显示。Wit_Rebot_HT 已将这套操作封装成 YAML 配置。

| 项目 | 高擎官方示例 | Wit_Rebot_HT |
|---|---|---|
| 配置入口 | 手工编辑 URDF 注释 | 修改统一 YAML 配置 |
| 相机选择 | 固定 D405 模型 | Gemini Pro Plus 或 D405 |
| 其他配件 | 分别修改模型 | 相机、指环、握把统一管理 |
| 负载模型 | 另外维护 | 随配件选择进入运行时负载 |
| 日常操作 | 修改 `camera_link` 和关节 | 不直接修改 URDF/Xacro 结构 |

配置链路如下：

```text
configs/instances/Wit_Rebot_HT_local.yaml（当前实物安装状态）
                         │
                         ▼
                  WIT_core.config
                         ▲
                         │
WIT_description/urdf/Wit_Rebot_HT_accessories.yaml（产品参数）
                         │
          ┌──────────────┼──────────────┐
          ▼              ▼              ▼
 Xacro / ROS 2      Pinocchio       Runtime / SDK
 外观与碰撞体        几何与动力学      有效负载与控制
```

> **图片占位 01｜配置文件位置**
> 截图要求：在 VS Code 中展开 `WIT_description/urdf/`，选中
> `Wit_Rebot_HT_accessories.yaml`，同时保留 `Wit_Rebot_HT.urdf` 和
> `Wit_Rebot_HT.xacro`。

---

## 2. 配置文件

打开：

```text
configs/instances/Wit_Rebot_HT_local.yaml
```

日常使用只修改实例的安装状态，也可以在 Web“实机配件与负载”中保存：

```yaml
accessories:
  camera:
    enabled: true
    model: gemini_pro_plus  # gemini_pro_plus 或 realsense_d405
  finger_rings:
    enabled: false
  handle:
    enabled: false
```

| 字段 | 可选值 | 说明 |
|---|---|---|
| `camera.enabled` | `false` / `true` | 是否安装相机及相机支架 |
| `camera.model` | `gemini_pro_plus` | 奥比中光 Gemini Pro Plus |
| `camera.model` | `realsense_d405` | Intel RealSense D405 |
| `finger_rings.enabled` | `false` / `true` | 是否同时安装左右两只夹爪指环 |
| `handle.enabled` | `false` / `true` | 是否安装腕部下方的长握把 |

`false` 表示拆除，`true` 表示安装，不要填写数字。

质量、质心、惯量、网格和碰撞体保存在
`WIT_description/urdf/Wit_Rebot_HT_accessories.yaml`。普通用户不要修改这些产品
数据；只有配件结构、材料或安装位置变化并重新测量后，才需要更新。

---

## 3. 不安装相机

末端没有安装相机和支架时：

```yaml
camera:
  enabled: false
  model: gemini_pro_plus
```

此时 `model` 字段会被保留，但相机模型和相机负载均不会启用。

> **图片占位 02｜关闭相机的配置**
> 截图要求：突出显示 `camera.enabled: false`。

启动模型显示：

```bash
cd ~/WIT_rebot
python WIT_ros2/run.py display
```

确认腕部只显示夹爪，不包含相机和相机支架。

> **图片占位 03｜取消安装前：无相机模型**
> 截图要求：完整显示 J5、J6、夹爪和相机安装区域。后续对比图应使用相同视角、
> 缩放比例和窗口尺寸。

---

## 4. 安装 Gemini Pro Plus

安装 Gemini Pro Plus 和对应支架后：

```yaml
camera:
  enabled: true
  model: gemini_pro_plus
```

保存文件并重新启动模型：

```bash
cd ~/WIT_rebot
python WIT_ros2/run.py display
```

程序会加载 Wit_Rebot_HT 的 Gemini Pro Plus 支架模型、实测质量以及 CAD 质心和
惯量参数。

> **图片占位 04｜Gemini Pro Plus 配置**
> 截图要求：突出显示 `enabled: true` 和 `model: gemini_pro_plus`。

> **图片占位 05｜Gemini Pro Plus 实物安装**
> 拍摄要求：机械臂侧前方约 45°，同时拍到 J6、夹爪、相机支架、相机正面和
> 线缆走向。

> **图片占位 06｜配置后：Gemini Pro Plus 模型**
> 截图要求：与无相机模型保持相同观察角度。

---

## 5. 安装 RealSense D405

安装 RealSense D405 和高擎配套支架后：

```yaml
camera:
  enabled: true
  model: realsense_d405
```

保存文件并重新启动模型：

```bash
cd ~/WIT_rebot
python WIT_ros2/run.py display
```

D405 的网格、安装位姿和参考负载参数来自 Panthera-HT 官方 SDK，已经转换到
Wit_Rebot_HT 的 `camera_link` 坐标约定。

> **图片占位 07｜RealSense D405 配置**
> 截图要求：突出显示 `enabled: true` 和 `model: realsense_d405`。

> **图片占位 08｜RealSense D405 实物安装**
> 拍摄要求：与 Gemini Pro Plus 实物图使用相同角度，并清楚显示 D405 支架。

> **图片占位 09｜配置后：RealSense D405 模型**
> 截图要求：与前两张模型图保持相同视角，便于比较安装位置和外形尺寸。

---

## 6. 指环和腕部握把

### 6.1 左右夹爪指环

实物同时安装左右两只指环后：

```yaml
finger_rings:
  enabled: true
```

模型会同时加入左右指环，末端负载增加约 `25.5 g`。

> **图片占位 10｜左右指环实物与模型**
> 图片要求：实物和模型使用近似视角，并用箭头标出两只指环。

### 6.2 腕部握把

安装腕部下方的长握把后：

```yaml
handle:
  enabled: true
```

模型会加入握把，其参考质量为 `60 g`。

> **图片占位 11｜腕部握把实物与模型**
> 图片要求：显示握把与腕部的连接位置，避免被夹爪遮挡。

如果相机、指环和握把均已安装，可同时启用：

```yaml
camera:
  enabled: true
  model: gemini_pro_plus

finger_rings:
  enabled: true

handle:
  enabled: true
```

只能启用实物上确实存在的配件，不要为了显示完整模型而启用未安装的负载。

---

## 7. 修改后的检查流程

### 7.1 关闭旧进程

先关闭正在运行的 MeshCat、RViz、MoveIt、重力补偿和控制程序。已经启动的进程
不会自动重新读取 YAML。

### 7.2 验证配置

```bash
cd ~/WIT_rebot
python WIT_ros2/run.py validate
```

确认没有报告无效相机型号、开关值或模型文件缺失。

### 7.3 检查模型

```bash
python WIT_ros2/run.py display
```

依次确认：

1. 相机型号与实物一致。
2. 相机和支架的朝向、安装高度正确。
3. 指环和握把没有漂浮、穿模或装反。
4. 夹爪开合时不会与腕部或相机明显干涉。
5. `camera_link`、夹爪末端和 TCP 的相对关系符合实物。

> **图片占位 12｜RViz 配件检查**
> 截图要求：显示 RobotModel 和 TF 坐标系，并保留左侧模型状态面板。

### 7.4 重新启动重力补偿

模型确认无误后，再启动带阻尼的重力补偿：

```bash
python WIT_ros2/run.py gravity damped
```

首次运行时托住机械臂。如果腕部明显下坠、上抬或持续对抗，应立即退出并核对
实物安装状态和 YAML 配置。

---

## 8. 自动生效范围与限制

配置会自动影响：

- ROS 2、RViz 和 MoveIt 中的外观、碰撞体和惯量。
- Pinocchio 与 MeshCat 中的配件几何模型。
- Runtime 与重力补偿使用的末端质量、质心和惯量。
- 指环和腕部握把带来的附加负载。

配置不会自动完成：

- 相机驱动、分辨率和帧率配置。
- 彩色、深度相机的内参标定。
- 相机与机械臂之间的手眼标定。
- 更换支架或改变安装角度后的外参更新。
- MuJoCo 和 Isaac Sim 静态场景的配件切换。

当前 MuJoCo 和 Isaac Sim 静态模型默认按 Gemini Pro Plus、无指环、无握把构建。
仿真场景需要其他组合时，应同步更新相应的静态模型。

---

## 9. 更换相机后必须重新确认标定

出现以下任一情况时，应重新进行手眼标定：

- Gemini Pro Plus 与 RealSense D405 互换。
- 拆装相机后无法保证完全回到原安装位。
- 更换相机支架或安装孔位。
- 相机发生转动、滑移或碰撞。
- 修改了 `camera_link` 的安装位姿。

模型中位置看起来正确，不能代替实机手眼标定。

> **图片占位 13｜`camera_link` 与 TCP 坐标系**
> 截图要求：同时显示相机坐标轴与夹爪 TCP 坐标轴，并标明两者不是同一个坐标系。

---

## 10. 常见问题

### 修改 YAML 后模型没有变化

完全关闭旧进程后重新运行：

```bash
python WIT_ros2/run.py display
```

如果仍未变化，重新构建：

```bash
python WIT_ros2/run.py build
python WIT_ros2/run.py display
```

### 启用相机后没有显示

`camera.model` 必须严格填写为：

```text
gemini_pro_plus
realsense_d405
```

不要填写 `D405`、`Gemini`、中文名称或带空格的名称。

### 模型正确，但重力补偿异常

检查实物相机型号、指环和握把开关是否与 YAML 一致，并确认修改后已经重新启动
控制程序。额外转接件和较重线缆也可能带来配置中未记录的负载。

### 更换相机后视觉抓取偏移

重新检查相机内参并进行手眼标定。`camera.model` 只负责机械模型与负载选择，
不会自动生成新相机的标定结果。

### MoveIt 异常碰撞或无法规划

检查配件是否穿模，以及实物支架是否与默认模型一致。自制支架需要重新建立视觉
网格、碰撞体、质量、质心和惯量，不能直接沿用默认参数。

---

## 11. 文件职责速查

| 文件 | 用途 | 日常是否修改 |
|---|---|---|
| `configs/instances/Wit_Rebot_HT_local.yaml` | 当前机械臂配件开关和相机型号 | 是 |
| `WIT_description/urdf/Wit_Rebot_HT_accessories.yaml` | 配件质量、惯量、网格等产品事实 | 否，除非重新测量 |
| `WIT_description/urdf/Wit_Rebot_HT.xacro` | 根据 YAML 组合 ROS 模型 | 否 |
| `WIT_description/urdf/Wit_Rebot_HT.urdf` | Runtime 标准机械臂模型 | 否 |
| `WIT_description/meshes/Wit_Rebot_HT/accessories/` | D405、指环和握把网格 | 否 |
| `WIT_description/SOURCE.md` | 第三方模型和参数来源 | 仅维护来源时修改 |

日常安装或拆除配件时，始终从实例配置或 Web 面板开始，不要照搬
高擎官方教程去删除或取消 `Wit_Rebot_HT.urdf` 中的代码注释。
