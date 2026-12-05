# 底盘参数迁移与机器人可视化 Full Spec

日期：2026-12-05；Revision：r2；状态：approved（桌面验收完成；真车未验）。
用户确认：r2 已批准。用户原话（2026-12-05）：「可以执行」。当前版本批准，不再索要 review。桌面 SIM/REPLAY/AdvantageScope 已验收通过，真车设备验收（FR-010）本轮无授权未做。
关联/替代/被替代的 spec：无范围重叠。`20261204-elevator-autonomy-demo`（r3 approved，已验收完成）为电梯逻辑来源，本任务复用其电梯 IO/日志契约，不追改该已完成 spec。

## 1. 背景与目标

2026 赛季 6766 底盘换装 SystemCore 主控，沿用当前 2027 工程（Java 25 / `org.wpilib.*` / Phoenix `26.70.0-alpha-2`）。本任务把 2026 旧工程（AdvantageKit6766，roboRIO 体系）已知的 CombatA 底盘硬件参数迁移到 2027 工程的 corvus 标准输入与生成链，并新增机器人本体 + 电梯伸缩的 AdvantageScope 3D 可视化。

要达到的行为：

- CombatA 底盘几何/传动/CAN/ID/零位/反转/电流限值经 `swerve.json` 重生成进官方生成常量；标定 Slot0 增益经 corvus `configs` 标准输入生成，由真实 IO 边界应用。
- 完整生产 Robot 在 SIM 下可同时驾驶底盘 + D-pad 电梯升降 + 禁用下落，并在 AdvantageScope 3D 看到机身随机动、电梯随实测高度伸缩。
- REPLAY 用同一可视化代码路径从恢复的输入重算组件位姿。

明确不做的事项（非目标）：

- **不刷固件、不部署、不动真实电压、不接真实电机**（硬约束；真车驱动另行用户授权且必须先核实固件/接线）。
- 不降级 2026、不建 roboRIO 分支、不引入双工具链；参数迁移 ≠ 能下载到旧 roboRIO。
- 不复原 1778 多机构物理；主臂/侧面机构在当前工程无 IO，只保持明确固定展示姿态。
- **不虚构 swerve 轮组 mesh 或轮子动画**；模型是 1778 公开简化模型，不是 6766 真车尺寸模型。
- 不新增第二套加速度/轮力前馈；PathPlanner generator 是唯一轮力来源。
- 不新增依赖、不加厂商 patch、不自建 asset 校验/hash/几何框架脚本。
- 不改按钮/auto/定位唯一性/100Hz·250Hz/REPLAY 边界；CombatB 仍未 commission；电梯 mock 仍未 commission；视觉与灯效各自 commission 边界不改；底盘 commission 不联动启用其他机构。

## 2. 现状与调研

工程是 Commands v2 swerve 起始工程，已含电梯演示。底盘 `Drive` 是唯一底盘 requirement，`runVelocity` 限速后交 PathPlanner `SwerveSetpointGenerator` 一次离散化 + 最终轮力，经 `DriveIOPhoenix.ModuleRequest` 下发。`DriveIOPhoenix` 用 CTRE 原生 `TunerSwerveDrivetrain`，**不手动 apply Slot0**，增益仅来自生成常量。

关键差距（详见 [调研](research.md)）：

- 当前 `swerve.json`（CombatA）是 corvus 示例值，与旧真车不符。
- 当前 `DriveConfig` 共享 `model(...)`（同一工厂硬编码值，非可变共享对象）使 A/B 同源、motor=`"Falcon500"`、mass54/inertia6.0/maxModule=生成4.57；旧真车行走电机为 KrakenX60，旧 Choreo 源配置 mass46.2/inertia10.11099365（标注非实测，非旧真车实测值）。
- corvus `swerve` schema 无增益字段 → 生成默认增益；但 corvus 26.70.0 **实际存在 `configs` 标准生成入口**，能生成 Slot0 标定增益（已实证 exit 0，见 [调研](research.md) §4），无需手写 DriveConfig 增益或规则例外。
- 当前无机器人本体可视化；电梯已有 `Elevator/Position` 实测高度可复用。
- 1778 2025 公开简化模型（6 GLB + config）已核实，几何已预览。

## 3. 拟议方案

### 3.1 swerve.json 重生成（CombatA）

按旧工程 `TunerConstants.java`（commit `dbbac622`）已知硬件参数改写 `generation/ctre/swerve.json`，再 `python scripts/generate_swerve.py` 重生成 `TunerConstants6766.java`（生成文件不手改）：

| 项 | 迁移值与来源 | swerve.json 字段 |
| --- | --- | --- |
| CAN 总线 | `can_s1`（本工程现有 `CANPort.CAN_S1`，SystemCore 内置 CAN；是新接线而非旧 CANivore，旧 `CANivore` 命名总线仅作历史来源） | `gyro.canbus` + 各 `device.canbus` |
| Pigeon id | 30 | `gyro.id` |
| 模块 drive/steer/encoder ID | FL 7/8/12、FR 1/2/9、BL 5/6/11、BR 3/4/10 | `modules[].drive_motor.device.id` + `steer_motor.device.id` + `encoder.id`（encoder 无 device 包裹） |
| encoder_offset | FL .18677、FR .27905、BL .38525、BR -.23267 | `modules[].encoder_offset` |
| wheel_radius | 1.960 in | `options.wheel_radius_in` |
| track | 554.55mm = 21.833 in | `horizontal/vertical_track_size_in` |
| drive/steer/coupling ratio | 6.026785714 / 26.090909091 / 3.857142857 | `module_config.drive_ratio/steer_ratio/coupling_ratio` |
| slip_current | 60 A | `drive_motor.constants.slip_current_limit` |
| steer stator limit | 60 A（旧 Tuner source 值，新 native 将应用；不声称旧 IO 已实测生效） | `steer_motor.constants.steer_stator_limit` |
| is_left/right_inverted | true / true | `options.is_left_inverted/is_right_inverted` |
| motor arrangement / free_speed_rps | `TalonFx` / 96.7（corvus 示例值，**非实测**，仅驱动生成 SpeedAt12Volts） | `drive_motor/steer_motor.constants` |

CombatB `swerve-b.json` 与 `TunerConstants12429` 不变。

### 3.2 标定增益生成与应用（官方 configs 入口）

**事实**：corvus 26.70.0 实际存在 `configs` 标准生成入口（`corvus configs java`，已实证 exit 0），能生成 `Slot0Configs` 标定增益。增益属官方生成链，**不需要规则例外、不需要手写 DriveConfig 增益**。

**输入**（`generation/ctre/` 增加标准 drive/steer configs JSON）：

- drive configs JSON：`schema_version="1"`、`model="TalonFX"`、`configs[].name="Slot0"`，params `kP/kS/kV/kA`，`type="double"`，`param_value` 为 JSON **数字**。换算后值（drive ÷ 6.026785714285714）：kP=.15965973333333333、kS=.2568625、kV=.12205576154074074、kA=.008675472213333334；kI/kD=0。
- steer configs JSON：kP100、kI0、kD.5、kS.1、kV2.501277226446281、kA0（源配置换算，非本轮实测）。

**生成**：`scripts/generate_swerve.py` 扩展为调用 `corvus configs java -i <input> -o <raw>`，保留对应 `*.java.raw`（`TalonConfigs6766.drive.java.raw`、`.steer.java.raw`）。raw 是 `TalonFXConfiguration` 局部表达式（无 package/import/class）。

包装成 `generated/TalonConfigs6766.java` factory——`driveConfiguration()`/`steerConfiguration()` 每次返回**新 `TalonFXConfiguration`**（官方 configs raw 包装），不新增共享可变记录、不修改共享 Tuner 静态常量。原 raw 不手改。

**应用**：`DriveIOCombatA` 构造方法 `super(...)` 之后调用 `protected DriveIOPhoenix.configureSlot0(TalonConfigs6766.driveConfiguration().Slot0, TalonConfigs6766.steerConfiguration().Slot0)`。`configureSlot0` 的两个参数都是 `Slot0Configs`，只对每个模块的 drive/steer 电机 `getConfigurator().apply(Slot0Configs)` 应用这两个 Slot0，检查返回 `StatusCode` 非 OK 即置 `resetFault` 并 `stop()`。`DriveIOCombatB` 构造不调用该方法。所有 `setModuleTargets`/`characterize` 仍沿用已有 `resetFault` 门控，无新增 provider/分支识别/重试/数据契约。

**不允许任何整份 `TalonFXConfiguration` apply 候选**——严禁 apply 整份 default `TalonFXConfiguration` 覆盖原 native feedback/inversion/currentlimits。硬件身份/几何来自标准 swerve，gain 来自标准 configs，都是官方生成源。仅 COMBAT_A 真实 IO 路径应用；SIM/REPLAY 不碰（无设备）。

**边界失败契约**：API 配置失败需在硬件边界明确失败、停止接纳输出，不能默认 gain 继续运行。只写现有官方 `StatusCode`/configurator 契约：apply 返回非 OK 即标记边界故障，`setModuleTargets` 检测到故障时 `stop()`（已有 `resetFault` 模式）。不自制重试框架/无意义 try-catch/循环；不手改 vendor。

**kA 生效性（不臆测）**：当前 `ModuleRequest` 只传 `SwerveModuleVelocity` + 轮力前馈，**未传 drive acceleration 字段**；native `VelocityVoltage` 是否实际消费 Slot0 kA 取决于请求是否带加速度目标，本轮无法在 native 内部证实。换算后的 kA 写入 Slot0，但其是否实际生效列为真车验证项（§5），不在 SIM 声称生效。

### 3.3 SpeedAt12Volts 与极速

- 旧配置 `kSpeedAt12Volts = 5.12` m/s 标注「实测」但**本轮无实测报告**，不称本轮已实测。
- `DriveConfig.maxModuleVelocity` 改用 Java 控制数据 `5.12`（来源旧配置，标注非本轮实测），是独立控制限速 source 值，不以假 free_speed 凑 5.12。
- native velocity 闭环官方忽略 `SpeedAt12Volts`（生成常量，仅诊断/计算用途）；生成派生的 SpeedAt12Volts 与 5.12 不一致属正常，不影响控制。
- 驾驶限速保留当前 `maxVelocity=4.0` m/s / `maxOmega=6` rad/s（保守、可解释，与极速独立）。
- 保留 96.7 作为 corvus 输入原示例 `free_speed_rps`（未实测），其派生的 `SpeedAt12Volts` 仅用于 open-loop 估算、native 闭环忽略；`DriveConfig.maxModuleVelocity` 独立取 5.12（来源旧配置），不从 96.7 反推极速。`PhysicsWorld` 与官方 Choreo 用已确认 KrakenX60 普通模型（`getKrakenX60(1)`）与统一 `DriveModel`，不混旧 PP settings。

### 3.4 电机型号与物理模型

- `DriveConfig.motor` 改 `"KrakenX60"`（用户已确认）。`MotorModels` 已支持 `KrakenX60`→`getKrakenX60(1)`，`proLicensed=false` 沿既有值，不声称开启 FOC/Pro。删除 Falcon500 候选。
- 轮径以有效 Tuner 为权威：1.960 in = 0.049784 m。
- 质量/惯量采用旧 Choreo 值：mass 46.2 kg、inertia 10.11099365 kg·m²，**标注「源旧配置导入、非实测」**；friction 1.2（已有相同值）。体质量/惯量不是本轮实测，不承诺真车自动精度。
- **CombatA 与 CombatB 各自配置**：修改 CombatA 不得因现有共享 `model(...)` 方法意外改变 CombatB 原 54/6.0/Falcon 等示例。`combatA()` 用 KrakenX60/46.2/10.111/5.12；`combatB()` 生成输入（`swerve-b.json`）、标定状态仍原值，SIM/REPLAY 选 A。
- 旧 PathPlanner `settings.json`（mass 74.088/MOI 6.883/track .546/radius .048/gear 5.143）与旧有效 Tuner 明显不符，**不采用**当硬件真值。
- 同一新 `DriveModel` 同时供 PathPlanner `RobotConfig`/`ModuleConfig` 与 `PhysicsWorld`，并同步官方 Choreo 模型重求解 `straight`/`arc`，不继承旧两份不一致模型。

### 3.5 CombatA commission 与边界

- `DriveConfig.combatA()` 改 `commissioned=true`（仅底盘；实车仍需固件/接线核实 + 用户授权才真驱动）。
- CombatB `commissioned` 不变（false）；电梯 mock `commissioned` 不变（false，不建真实电机）；视觉/灯效各自 commission 边界不改。
- 底盘 commission **不联动**启用电梯或其他机构。

### 3.6 机器人可视化（纯输出层）

新增轻量 `visualization/RobotVisualizer.java`（**纯计算/输出，无 Subsystem，不进 beforeScheduler 输入阶段**），在 `RobotContainer.afterScheduler` 调用，只 `Logger.recordOutput`：

- **只消费已 `processInputs` 的 Elevator 快照**：通过 Elevator Java 对象 `positionMeters()` 读 `inputs.positionMeters`（本周期已记录输入），不读 `Elevator/Goal`。**不从 NT 读计算值、不把日志字段当直接 Java 属性**。
- **不消费 modulePositions、FusedPose 或 Localization**：轮组无轮模型 GLB，不输出轮组 pose。机身移动由 AS base 位姿带动整套 components。
- 输出 `Robot/Components`（`Pose3d[]`，恰好 5 个**纯 robot-relative 绝对位姿**，对应 model_0..4）。base robot 位姿**不进该数组**，不输出 base pose 重复字段；base 单独由 AdvantageScope 绑 `Localization/FusedPose`。

组件位姿规则（**绝对 robot-relative，不乘机身 Pose3d**——AS 会以 base 位姿为父变换）：

| model | 部件 | 位姿（robot-relative，z 随 h） |
| --- | --- | --- |
| 0 | BaseStage（固定电梯架） | `(-.18, 0, .10)` |
| 1 | FirstStage（一级伸缩架） | `(-.18, 0, .10 + h/2)` |
| 2 | Carriage（滑块） | `(-.18, 0, .10 + h)` |
| 3 | 主臂（pivot 已置零） | `(-.18+.0889, 0, .10+.22225+h)` |
| 4 | 侧面机构（pivot 已置零） | `(-.3302, 0, .17145)`（**绝对**，不随 h） |

`h = Elevator/Position`（本工程单自由度电梯级联规则，非 1778 实测）。组件 rotation 保持展示姿态，**明确 identity**；raw Y 向上由 config `zeroedRotations(x90,z90)` 变换，`zeroedPosition` 全 0（原 GLB 导出原点已内置 pivot，不二次减）。该可视化级联来自当前单自由度演示，不声称 1778 实测机构。若 AS 校准发现导出偏移只变 config/视觉坐标，不碰物理模型。

- REPLAY：`Logger.processInputs` 恢复 `Elevator/Inputs`，可视化由恢复输入重算，同一代码路径。
- SIM 真值（`Simulation/GroundTruth`、`Simulation/Elevator/Position`）仅作观测对照，可视化不读估计器作真值；其真值不作为控制。

### 3.7 AdvantageScope 资产与 config

- 6 个 1778 GLB 原字节复用，放 `dashboards/advantagescope/assets/Robot_1778_2025/`（model.glb + model_0..4.glb + config.json）。**仅供桌面 AS 使用，Robot runtime 不消费，不塞 `src/main/deploy`** 把无用途 GLB 上传主控。
- 模型 raw Y 向上；config 整体 `Rz90*Rx90`（raw x→robot y、raw y→robot z、raw z→robot x），component 用 pose 时 `zeroedRotations` 设 `(x90, z90)`、`zeroedPosition` 全 0。
- 资产 name 与文档明确「1778-2025 展示模型，非 6766 真车尺寸模型」；底盘 CAN/几何/物理来自 6766 旧工程。
- 现有 `dashboards/advantagescope/README.md` 同步：选择 assets 父文件夹步骤 + base 绑 `Localization/FusedPose` + `Robot/Components` 绑 component。
- 协调者负责 6 GLB 与 config 多模态处理；GLM 负责视觉 Java 与 docs。模型源固定 commit `217cfdb6589dd6054423131d7f218d7c9b74bc71`，保留原许可 LICENSE.txt。

### 3.8 部署前提（不本轮执行）

SystemCore image 14+、FIRST DS alpha7+、所有 Phoenix 运动设备 26.70.x 固件（CTRE changelog 硬要求）。**CANivore 设备本轮已不用**（改接 SystemCore 内置 CAN），从本轮固件必需清单移除。不本轮刷固件/部署；真车驱动另行授权且必须先核实固件/接线。

### 3.9 不变化的项

- 周期顺序、定位唯一性、REPLAY 边界、按钮/auto/灯效/视觉 commission 不改。
- 不改 vendordeps、不加依赖、不改 PhysicsWorld 物理积分结构（只改参数）、不引入 hoot 路径（26.70 已移除该构造）。
- 现行硬约束继续成立：标准生成链现在两种输入（swerve + configs），生成文件不手改、generator 负责一次离散化与最终轮力。

## 4. 需求与验收

| ID | 需求 | 可判定的验收标准 | 验证方式 |
| --- | --- | --- | --- |
| FR-001 | CombatA 硬件身份经重生成进官方常量 | 生成 `TunerConstants6766` 含旧 ID/offset/ratio/track/wheel/`can_s1`/Pigeon30；`./gradlew build` 通过 | 比对生成文件 + build |
| FR-002 | 标定增益官方生成 + 边界 apply | `generated/TalonConfigs6766` 含 drive/steer Slot0 factory；换算后 drive kP/kV/kA = 旧值 ÷ 6.026785714，kS 不变；steer 原值；`DriveIOPhoenix` 构造后 apply 仅 Slot0；apply 失败标记边界故障并 stop | 代码审查 + 单元换算测试 |
| FR-003 | 文档澄清生成链两种输入与可视化输出契约 | `README.md`（CombatA 迁移状态、标准生成两入口 swerve+configs、AS 入口）、`ARCHITECTURE.md`（生成来源两入口、可视化纯输出层在 afterScheduler）、`src/main/java/frc/robot/subsystems/drive/AGENTS.md`（生成链两种输入 + apply 仅 Slot0）、`docs/guidance/calibration.md`（生成增益与硬件前提 commissioning）、`docs/reference/coordinates-config.md`（robot-relative 组件坐标与 AS 父变换）、`docs/reference/logging.md`（`Robot/Components` 新输出契约）、`dashboards/advantagescope/README.md`（assets 父目录选择 + base/component 绑定）列实际影响；旧 report 不追改 | 文档审查 |
| FR-004 | 物理模型统一 | 同一 DriveModel 供 PP generator 与 PhysicsWorld；Choreo straight/arc 重求解；CombatA KrakenX60/46.2/10.111/5.12，CombatB 不回归 | 代码 + Choreo 文件审查 |
| FR-005 | SIM 完整驾驶+电梯 | 生产 Robot SIM 下底盘可驾驶、D-pad 上/下电梯升降、禁用下落；上下请求 1.10/.20 沿既有容差 .02/稳定 .05mps/.2s；禁用 0V 下落 | SIM wpilog（不降级为「已编译」） |
| FR-006 | 可视化字段正确 | `Robot/Components` 恰好 5 个 Pose3d 纯 robot-relative；组件逐项 Z 应是上述 h 函数，与 goal 没到时不同；base 不在数组、不输出重复字段 | wpilog 字段 + 真实 AdvantageScope 截图 |
| FR-007 | REPLAY 重算一致 | 原生 REPLAY 恢复同源输入后 `Robot/Components` 逐帧对比数组坐标（合理浮点容差）；其真值不作为控制 | REPLAY wpilog 对比 |
| FR-008 | 不伪造通过 | 真实 AdvantageScope 截图（低/高位）+ REPLAY 对比；base yaw 90deg 后组件仍 robot-relative，AS 不二次 field transform；未跑平台不填通过 | 截图 + 对比 |
| FR-009 | 边界不回归 | CombatB/电梯 mock 仍不 commission；按钮/auto/定位/100Hz·250Hz/REPLAY 边界不变 | 代码审查 + 现有测试不回归 |
| FR-010 | 真车可驱动（独立设备验收） | 固件/端口/ID 一致、已标定 offset 未因拆装变化、禁用 0 输出/小范围前后横移转向/停车；**本轮无授权实际部署/输出电压，交付报告标设备未验证，不因编译就写达成** | 报告标注验收缺口 |

未验证项（明确）：真车驱动（需固件/接线核实 + 用户授权，本轮不做）；kA 在 native 内部是否实际生效（真车验证项，SIM 不声称）；Windows/Linux 跨平台 AS GUI 待平台验收；实车 AdvantageScope 截图待真车日志。

## 5. 实施与未决问题

实施顺序与文件对应见 [实施计划](plan.md)，任务清单见 [tasks.md](tasks.md)，验证见 [test-plan.md](test-plan.md)。

未决问题/假设：

- kA 生效性：换算写入但 native 是否消费列为真车验证项，SIM 不声称。
- 真车固件/部署：SystemCore image14+/DS alpha7+/26.70.x 固件为部署前提，本轮不执行；真车设备验收见 FR-010。

## 6. 修订与交付

| Revision | 改变了什么 | 文档同步 | 用户确认 |
| --- | --- | --- | --- |
| r1 | 初版。整合代码审计与协调者网页/模型证据，落实 11 项复核纠正。 | spec、plan、research、tasks、test-plan | 待 review |
| r2 | 用户已确认 SystemCore/native CAN/Kraken 与 configs 官方入口；CAN 改 SystemCore 内置 `can_s1`、电机改 KrakenX60、增益改官方 configs 生成（删规则例外）、坐标乘法 bug 修正（纯 robot-relative）、删轮组可视化承诺、资产移 dashboards assets、CombatA/B 各自配置、真车独立设备验收、研究补完整 repo 链接。 | 五文档同步 | 已批准（2026-12-05 原话「可以执行」） |

目标/范围/行为/验收/关键方案变化时先更新并 review 修订版。完成验收后新增 `report.md`（当前尚不存在，不写作失效 Markdown 链接），把最终行为与实际验收写入其中，不改写已完成历史 spec。本轮不 commit/merge/push/deploy，不动真车；正式 spec 本身允许审批前编写。
