# Wit_Rebot_HT 抓取控制问题修复交接

> 日期：2026-12-01  
> 机器人：Wit_Rebot_HT，7 轴（J1～J6 机械臂，J7 夹爪）
> 目的：把当前实机抓取、MIT/POS_VEL 跟踪、夹爪和分析工具问题交给后续开发人员修复。  
> 重要：本文中的 TCP 误差由编码器反馈和同一 URDF 正运动学计算，不是外部测量仪测得的绝对定位误差。

---

## 1. 当前结论

使用同一份香蕉视觉结果、同一组关节路径、同一 TCP 和同一验收门限，分别执行了
POS_VEL 与修改后的 MIT 抓取。

- POS_VEL 完成了预抓取、夹取、抬升、放回、松开、撤离和安全回零。
- MIT 完成夹取和抬升，但放回位经过一次反馈微调后仍超过 2 mm 门限，程序安全中止。
- 当前生产条件下 POS_VEL 的静态定位和动态跟随都明显好于 MIT。
- MIT 的主要问题不是 J5 曲线的阶梯形状，而是承重轴和腕部轴在负载姿态下的动态及静态残差。
- 当前活动负载仍为 `empty_tool`，没有加入临时相机和支架的质量、质心、惯量，这是 MIT 重力前馈误差的首要排查项。

当前建议：在这些问题修复并复测以前，抓取机械臂默认使用 POS_VEL；MIT 不应通过
放宽抓取安全门限投入默认抓取流程。

---

## 2. 复现条件

### 2.1 使用的抓取计划

```text
WIT_vision/graspnet/records/ordinary_grasp_20261201_134049.json
WIT_vision/graspnet/records/ordinary_grasp_20261201_134049.plan.json
```

目标几何数据：

```text
识别目标宽度：12.62 mm
规划夹爪宽度：18.62 mm
识别目标高度：19.69 mm
计划 TCP 下移：20.0 mm
```

### 2.2 实机命令

POS_VEL：

```bash
cd "$(git rev-parse --show-toplevel)"

miniforge3/envs/wit-pinocchio/bin/python \
  WIT_vision/graspnet/tools/Wit_Rebot_grasp_execute.py \
  --plan WIT_vision/graspnet/records/ordinary_grasp_20261201_134049.plan.json \
  --control-mode posvel \
  --confirm-unchanged-scene \
  --auto-continue
```

MIT：

```bash
cd "$(git rev-parse --show-toplevel)"

miniforge3/envs/wit-pinocchio/bin/python \
  WIT_vision/graspnet/tools/Wit_Rebot_grasp_execute.py \
  --plan WIT_vision/graspnet/records/ordinary_grasp_20261201_134049.plan.json \
  --control-mode mit \
  --confirm-unchanged-scene \
  --auto-continue
```

### 2.3 原始日志

```text
POS_VEL:
logs/witd/wit_rebot_ht/witd_kinematics_posvel_1796108716612.csv

MIT:
logs/witd/wit_rebot_ht/witd_kinematics_mit_1796108793996.csv
```

图表和第一次对比报告：

```text
WIT_vision/graspnet/records/analysis/control_mode_compare_20261201/
├── README.md
├── posvel_motion.png
└── mit_motion.png
```

注意：`records/` 与 `logs/` 当前被 `.gitignore` 排除。仅提交本 MD 时，接手人员能看到
完整数值和修复要求，但看不到原始 CSV/PNG；需要把上述两个 CSV、两张 PNG 和抓取
JSON 作为附件单独发送，或者经评审后复制到允许版本管理的诊断资料目录。

POS_VEL 轨迹图：

![POS_VEL 抓取轨迹](../WIT_vision/graspnet/records/analysis/control_mode_compare_20261201/posvel_motion.png)

MIT 轨迹图：

![MIT 抓取轨迹](../WIT_vision/graspnet/records/analysis/control_mode_compare_20261201/mit_motion.png)

---

## 3. 实测结果

### 3.1 静态末端误差

以下结果取每个稳定阶段末尾 0.5 s 的关节反馈中位数，再通过同一 URDF 计算 TCP。

| 位姿 | POS_VEL | MIT | 结果 |
|---|---:|---:|---|
| 观察位 | **0.229 mm** | 3.245 mm | POS_VEL 更好 |
| 预抓取 | **0.519 mm** | 2.059 mm | POS_VEL 更好 |
| 抓取位 | **0.552 mm** | 1.221 mm | MIT 已执行一次微调 |
| 抬升位 | **0.321 mm** | 7.009 mm | MIT 微调后仍超出 3 mm 质量目标 |
| 放回位 | **1.059 mm** | 4.226 mm | MIT 超过 2 mm 安全门限并中止 |
| 撤离位 | 0.155 mm | 未执行 | MIT 已中止 |
| 观察位返回 | 0.635 mm | 未执行 | MIT 已中止 |

### 3.2 动态跟随误差

统计所有非回零 `*_move` 阶段：

| 指标 | POS_VEL | MIT |
|---|---:|---:|
| TCP 动态 RMS | **5.890 mm** | 10.411 mm |
| TCP 动态 P95 | **10.674 mm** | 21.548 mm |
| TCP 动态峰值 | **12.623 mm** | 26.580 mm |
| 六轴关节动态 RMS | **0.009601 rad** | 0.015632 rad |
| 最大关节动态误差 | **0.038761 rad** | 0.063412 rad |

该比较反映的是两套当前生产配置的实际效果。两者几何路径相同，但时间参数不同：
POS_VEL 使用自己的 Ruckig 参数，MIT 使用抓取自由段/接触段限速。若要只比较控制律，
还需要增加一组严格统一时间参数的测试。

### 3.3 MIT 稳态残差主要关节

反馈减原始计划目标，单位 rad：

| 位姿 | 主要残差 |
|---|---|
| 抓取 | J2 `+0.005915`，J3 `+0.014678`，J4 `-0.014785` |
| 抬升 | J2 `+0.016843` |
| 放回 | J3 `-0.007313`，J4 `-0.007245` |

MIT 日志中保持积分达到配置上限：

```text
J2 最大保持积分：0.50 N·m（达到上限）
J3 最大保持积分：1.00 N·m（达到上限）
J4 最大保持积分：0.60 N·m（达到上限）
```

最终力矩前馈没有触发软件饱和，但积分长期顶到上限说明模型前馈、摩擦补偿或刚度中
至少有一项无法覆盖真实负载。不能直接继续增大积分上限，必须先修正负载模型。

### 3.4 夹爪结果

| 指标 | POS_VEL | MIT |
|---|---:|---:|
| 接触判定 | HELD | HELD |
| J7 接触位置 | 0.07 rad | 0.60 rad |
| J7 接触力矩 | 1.17 N·m | 0.15 N·m |
| 实测法向抬升 | 79.0 mm | 72.0 mm |

POS_VEL 夹得明显更深、更紧；MIT 更柔和。香蕉属于软物体，POS_VEL 虽然成功抬升，
但目前的接触力度不宜直接视为最终参数。

---

## 4. 待修复问题

## P0-1：活动负载模型与实物不一致

### 已确认事实

```text
configs/active.yaml
payload: configs/payloads/empty_tool.yaml

configs/payloads/empty_tool.yaml
mass_kg: 0.0
center_of_mass_m: [0.0, 0.0, 0.0]
```

实物末端安装了 Gemini Pro Plus 和临时相机支架，当前 URDF/负载配置没有完整表达这
部分负载。MIT 直接依赖 Pinocchio 重力力矩前馈，因此对该错误更敏感。POS_VEL 也
使用同一个重力模型生成位置前馈，只是驱动器内部位置环暂时掩盖了部分模型误差。

### 修复任务

1. 实测相机、支架及其他 URDF 未包含部件的总质量。
2. 测量该附加负载相对 `tcp_link` 的三维质心。
3. 估算或实测惯量矩阵。
4. 新建独立负载文件，例如：

   ```text
   configs/payloads/panthera_gemini_temporary.yaml
   ```

5. 不要把 URDF 已经包含的夹爪质量重复加入 payload。
6. 使用 `--payload` 做会话级 A/B 测试，验证后再修改 `configs/active.yaml`。
7. 最终相机支架完成后更新 URDF，并重新做手眼标定。

### 验收标准

- 同一抓取计划重复 5 次，MIT 抓取、抬升、放回静态 TCP 模型误差均小于 2 mm。
- J2/J3/J4 保持积分不应在多数稳定阶段持续顶住上限。
- 修改负载后不允许通过扩大位置门限获得“通过”。

---

## P0-2：MIT 在负载姿态下跟随和稳态误差过大

### 当前配置

```yaml
kp: [8.0, 22.0, 22.0, 4.0, 4.0, 2.0]
kd: [1.5, 2.4, 2.4, 0.7, 0.7, 0.4]
tau_scale: [1.0, 1.0, 1.0, 1.0, 1.0, 1.0]
```

相关文件：

```text
configs/controllers/Wit_Rebot_HT/mit.yaml
WIT_runtime/src/witd_main.cpp
WIT_control/
```

### 已确认现象

- MIT 的动态 TCP RMS 是 POS_VEL 的约 1.77 倍。
- 抓取位第一次到达误差为 6.819 mm，反馈微调后才降到约 1.2 mm。
- 抬升微调后仍约 7 mm。
- 放回微调后仍约 4.2 mm并触发安全中止。
- 误差主要来自 J2/J3/J4，J6 动态误差也明显偏大。

### 修复顺序

1. 先完成 P0-1 负载模型修复。
2. 固定同一组关节路径和运动时间，分别记录正向、反向、带载和空载数据。
3. 分轴检查 Kp/Kd，而不是一次整体提高：
   - Kp 太低会产生稳态柔软和位置残差；
   - Kp 太高会引入冲击和振荡；
   - Kd 太低会过冲；
   - Kd 太高会使运动发涩并扩大动态滞后。
4. 重新验证 `tau_scale`、方向摩擦前馈和保持积分。
5. 检查反馈延迟与目标采样时刻，不要把正常延迟误差积成方向补偿。
6. 保留当前 2 mm 抓取门限和有界反馈微调。

### 禁止做法

- 不要直接把 J2/J3/J4 积分上限继续放大。
- 不要用单一姿态拟合全局关节零偏。
- 不要为了让测试通过而放宽抓取/放回 TCP 门限。
- 不要仅根据一条运动方向调整摩擦补偿。

### 验收标准

- 相同时间参数下，MIT 动态 TCP P95 小于 10 mm。
- 抓取、抬升、放回首次到达均小于 2 mm；反馈微调不应成为每次必需步骤。
- 每种方向至少重复 5 次，没有可见振荡、换向冲击或单周期位置跳变。

---

## P0-3：POS_VEL 与 MIT 夹爪控制模式不能混用

### 根因

Panthera 的 J1～J7 共用同一个 CAN-FD 控制包。HighTorque SDK 不允许同一包中
J1～J6 使用 POS_VEL、J7 同时使用 MIT。旧代码在任何机械臂模式下执行 `grasp`
都会把 J7 切换到 MIT，导致：

```text
Gripper grasp rejected: J7 feedback disappeared during contact-close
```

### 当前已修改

```text
WIT_runtime/src/witd_main.cpp
```

- MIT 机械臂：J7 继续使用低力矩 MIT 接触闭合。
- POS_VEL 机械臂：J7 使用小步渐进 POS_VEL 闭合，接触后锁定当前位置。
- 已重新编译，`build/wit-rebot-ht-check` 的 10 项 C++ 测试全部通过。

### 后续任务

1. 对该修改做代码评审并增加自动化测试，明确禁止同一 CAN 端口混合模式。
2. 增加 POS_VEL 夹爪接触模拟测试：空抓、软物体、硬物体、反馈丢失和超时。
3. 异常时必须保持或松开夹爪并安全回零，不能残留闭合速度命令。

---

## P1-1：POS_VEL 夹爪对软物体力度偏大

### 已确认现象

POS_VEL 在 `0.07 rad / 1.17 N·m` 才判定接触；MIT 在
`0.60 rad / 0.15 N·m` 判定接触。当前电机角到真实指尖开度的标定仍只有参考值：

```yaml
gripper_rad_to_m_reference: 0.01
```

### 修复任务

1. 标定 J7 电机角到两指尖实际间距的曲线，不能继续假设全行程线性。
2. POS_VEL 接触判断应组合使用：
   - 实际位置与小步目标的滞后；
   - 速度下降；
   - 力矩上升；
   - 连续确认时间。
3. 设置最大额外闭合量、最大接触力矩和总超时。
4. 增加至少“柔和/标准”两种夹持等级；默认抓香蕉等软物体时使用柔和等级。
5. 不要依赖 YOLO 类别硬编码力矩，夹持等级应是任务参数。

### 验收标准

- 香蕉能够稳定抬升且没有明显压瘪。
- 塑料瓶不会滑落，也不会被明显压瘪。
- 空抓能够可靠返回 `EMPTY`，并且不会长时间顶在机械闭合端点。

---

## P1-2：CSV 缺少 J7 和接触闭合阶段，分析工具无法完整复盘

### 已确认问题

当前运动 CSV 只记录 J1～J6 和 TCP，没有 J7。`grasp` 接触闭合循环也没有独立
CSV phase，因此只能从终端输出看到 J7 接触位置和力矩。

修复前运行分析器会报：

```text
ValueError: phase is absent: []
```

### 修复任务

在 CSV 中增加：

```text
j7_target_rad
j7_command_rad
j7_actual_rad
j7_v_rad_s
j7_tau_nm
j7_control_mode
gripper_contact_state
```

并给接触闭合、接触保持、松开增加明确 phase。

相关代码：

```text
WIT_runtime/src/witd_main.cpp
WIT_commissioning/analysis/Wit_Rebot_plot_motion_csv.py
WIT_vision/graspnet/tools/Wit_Rebot_analyze_grasp_execution.py
```

---

## P1-3：分析器把语义阶段写死为 command_N，重试后阶段编号失效

### 根因

`Wit_Rebot_analyze_grasp_execution.py` 当前写死：

```text
command_5_settle = grasp
command_6_settle = lift
command_9_gripper = release
```

但是反馈微调会多产生一个 command，导致后续编号整体偏移；流程提前中止时某些阶段
根本不存在。因此当前分析器不能可靠分析真实抓取日志。

### 修复方案

1. 运行时直接写语义 phase，例如：

   ```text
   observation_move
   observation_settle
   pregrasp_move
   grasp_move
   grasp_trim
   gripper_close
   lift_move
   replace_move
   release
   retreat_move
   safe_home
   ```

2. 或额外保存一份命令编号到语义名称的事件清单。
3. 分析器必须支持完整流程、反馈重试、门限中止和紧急松开。
4. 添加 POS_VEL/MIT 一键对比报告，不再依赖人工解析终端输出。

---

## P1-4：URDF 没有有效碰撞几何，当前自碰撞检查实际为空

离线门检输出：

```text
active URDF has no collision geometry, so model self-collision was not evaluated
```

这意味着当前所谓的“路径碰撞检查”只采样了关节路径，并没有真实机械臂几何碰撞对。

### 修复任务

1. 给活动 Panthera URDF 加入简化碰撞几何。
2. 加入夹爪、相机支架和相机外壳的碰撞体。
3. 抓取规划加入桌面/箱体环境碰撞。
4. 验证生成的 collision pair 数量大于零，并添加已知碰撞/无碰撞测试用例。

---

## P2-1：J5 曲线呈阶梯和少量跳动

### 判断

J5 目标通常只有约 `-0.0043 rad`，而 HT 反馈量化约为：

```text
0.00062831853 rad/count ≈ 0.036°/count
```

因此完整 J5 目标只有约 7 个编码器计数。图中反馈呈台阶是预期量化现象，不应把它
误判成毫米级抓取误差的主因。

本次整段统计：

```text
POS_VEL J5 RMS：0.0332°，最大：0.2046°
MIT J5 RMS：0.0864°，最大：0.2520°
```

相比 J2/J3/J4/J6，J5 不是当前 MIT 抓取失败的主要来源。

### 仍需检查

- POS_VEL J5 补偿死区目前为 `0.0005 rad`，略小于一个反馈格
  `0.000628 rad`，可能导致相邻格来回切换。
- 对比 `0.0005` 与 `0.0007 rad` 死区的重复测试，观察是否减少微抖，而不是直接
  给原始反馈做平滑后再用于控制。
- 绘图可以额外显示原始计数值，明确区分编码器量化与控制振荡。

### 验收标准

- 稳态时不持续在相邻计数之间高频往返。
- 死区修改不能恶化 TCP 姿态或抓取点精度。

---

## P2-2：控制模式默认值仍硬编码在执行脚本

`Wit_Rebot_grasp_execute.py` 已支持：

```text
--control-mode posvel
--control-mode mit
```

但默认值目前仍是 MIT。建议把生产默认模式移到配置文件，例如：

```text
WIT_vision/graspnet/config/graspnet.yaml
execution:
  control_mode: posvel
```

CLI 参数只作为本次运行覆盖值。切换默认值前必须保留显式日志输出，确保每次实抓都能
看到实际使用的控制模式。

---

## 5. 建议修复顺序

1. 测量并接入真实相机/支架 payload。
2. 修复并测试 J7 日志、接触闭合与软物体夹持力。
3. 给日志加入语义 phase，修复自动分析器。
4. 在统一运动时间下重新做 POS_VEL/MIT 5～10 次 A/B 对比。
5. 基于真实 payload 调节 MIT 的 Kp/Kd、重力前馈、摩擦和保持积分。
6. 增加完整碰撞几何和环境碰撞检查。
7. 验证通过后，把抓取默认模式配置为最终选定控制器。

---

## 6. 最终验收建议

对同一固定治具中的香蕉、塑料瓶和刚性方块分别执行至少 10 次：

| 项目 | 建议门限 |
|---|---:|
| 抓取位模型内 TCP 误差 | ≤ 2 mm |
| 抬升位模型内 TCP 误差 | ≤ 2 mm |
| 放回位模型内 TCP 误差 | ≤ 2 mm |
| 动态 TCP P95 | ≤ 10 mm |
| 抬升成功率 | ≥ 95% |
| 放回流程完成率 | ≥ 95% |
| 夹爪空抓判定 | 100% 正确 |
| 安全中止后失能/回零 | 100% 正确 |

此外必须增加一种外部精度验证方式，例如固定 ChArUco、外部相机或测量治具。当前 CSV
只能证明控制器相对编码器和 URDF 的跟踪效果，不能单独证明真实 TCP 的绝对定位精度。

---

## 7. 当前已验证的代码状态

本轮已经完成但仍需要后续开发人员评审的修改：

```text
WIT_vision/graspnet/tools/Wit_Rebot_grasp_execute.py
  - 增加 --control-mode posvel|mit
  - 控制器配置和启动菜单随模式选择

WIT_runtime/src/witd_main.cpp
  - 修复 Panthera 同一 CAN 包混合 MIT/POS_VEL 导致 J7 丢反馈
  - POS_VEL 模式下增加小步渐进夹爪接触闭合

WIT_commissioning/common/kinematics.py
  - 补充 pathlib.Path 导入，修复启动器 NameError
```

验证结果：

```text
python -m py_compile：通过
build/wit-rebot-ht-check：构建通过
ctest：10/10 通过
POS_VEL 实机完整抓取：通过
MIT 实机抓取：放回位精度门限中止
```


## 8. 本轮修复与验证入口

- `graspnet.yaml` 的 `execution` 默认选择 POS_VEL 和柔和夹持，支持 `--control-mode` 和 `--grip` 单次覆盖。普通运动学的轨迹配置仍由各自控制器读取。
- Panthera 的 POS_VEL 闭合指令携带 J7 独立力矩上限。柔和档为 0.25 N·m，标准档为 0.50 N·m。闭合先确认反馈新鲜，再按目标滞后、速度和力矩持续确认接触。上述数值是电机侧调试起点，真实指尖夹持力还需实测。
- 运动 CSV 记录 J7 的目标、下发位置、反馈、模式和接触状态。抓取记录包含闭合、保持、松开和反馈重试的独立阶段。旧 CSV 按计划关节目标和执行顺序推断机械臂阶段，未记录的闭合数据在报告中为空。
- Panthera 活动 URDF 的九个连杆网格同时用于碰撞检测。规划和执行都会采样关节路径、夹指不同开度以及目标附近的支撑面。箱壁可通过 `execution.scene_boxes` 加入，每项写 `name`、`center_m`、`size_m` 和可选 `rpy_rad`，坐标基于 `base_link`。
- 相机与支架可由实测负载 YAML 追加 `collision_boxes`，字段同上，坐标基于该 YAML 的 `frame`。夹爪实测开度填入机器人 profile 的 `description.gripper_mapping.opening_calibration`，每组为 `[指尖间距_m, 电机位置_rad]`，按开度升序排列。

复盘两种控制模式时，执行入口使用相同的 `--matched-timing` 和同一个负载 YAML。分析入口通过
`--compare-runtime-csv` 接收第二份日志并生成 `comparison.json`。报告按第一条名义轨迹配对，
仅在目标和用时均接近时标为同时间对照。抓取、抬升和放回的首次到位误差与重试值分别记录。

只读验证使用 `Wit_Rebot_grasp_plan_preview.py --no-viewer` 和 `Wit_Rebot_grasp_execute.py --dry-run`。
模型增加碰撞几何后需要重新生成计划。文档中的旧香蕉样本在 5 mm 规划抬高量下触发约
5.1 mm 指尖下穿门检，同一份记录以 12 mm 重新规划可通过采样门检。这组高度仅用于
验证旧场景数据。

相机装机质量、质心、惯量、外形和 J7 开度曲线仍需实测。抓取执行器要求相机任务加载实测负载
后才启动电机。在补足数据后，还需按第 6 节进行重复抓取和 MIT 参数验收。
