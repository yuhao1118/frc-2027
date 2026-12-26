# 实施计划

[需求与批准记录](spec.md) · [验收](test-plan.md) · [r2 实施结果](report.md)。r1、r2 原样保留。[r3 设计复审](#r3-合入前设计复审)已确认。

## D · 谁决定推杆方向

从 `src/main/java/frc/robot/` 阅读。问题是“哪一个按钮会改变左杆含义”。现有 controls 已负责输入与驾驶视角，commands/drive 已负责把驾驶意图变成底盘请求。沿用这两处，无需新的模式、坐标转换类或按钮仲裁。

| 文件 | 拟改动 |
| --- | --- |
| `controls/ControlBindings.java` | D1 删除 Start 触发、RequestResetForward 和 ResetForward 命令。不能保留只打断默认驾驶再停车的空命令 |
| `controls/DriverControls.java` | D1 删除 headingOffset、重置入口和额外角度合成。日志与 DriveRequest 同用 allianceForward。D2 删除请求中的 robotRelative 开关 |
| `controls/DriverIO.java`、`DriverIOGamepad.java` | 保留原有按钮采样与旧输入键，更新注释区分原始按键和生效动作。ResetForward 代表 Start，RobotRelative 代表 LB，均不再代表实际切换。D1 单独实施时 LB 仍有效 |
| `commands/drive/DriveCommands.java`、`AssistDriveAlongLine.java` | D2 删除平移和横向接管中的车身参考分支，去掉 lateralOverride 不再使用的 heading 参数。保留 field → robot 的最终转换，避免把辅助方向改反 |
| `commands/drive/TeleopDrive.java`、`DriveWithHeading.java` | 复核共用转换。保持默认驾驶、保向、释放交还及失效停车。车头角来自 PoseState，不随屏幕旋转 |

只去掉 Start 可以消除持续偏转，保留临时车身操作。两项都去掉后所有手动平移与沿线接管都用同一个参考。保留原始按钮供排查和回放，避免为消除两个操作另做兼容逻辑。旧记录按新行为重算，若要复现旧偏移请用当时版本。新旧两种回放都不改写源文件。

不改变摇杆符号、死区、速度整形、限流、红蓝变换、定位、路径跟随、底盘 IO 或主循环。驾驶用联盟基准和当前车头，最终仍由 Drive 接收车身速度。以后仅调整慢速倍率只改 DriveCommands，不应改控制绑定或路径规划。

## M · 为什么日常 DS 和历史回放可以不同

r1 曾考虑装配后移除再发布。核对 WPILib 源码后发现父构造器会先发布一次，存在旧项短暂可见的风险。实际采用同一套原生注解和 removeOpMode，在父类第一次发布前裁剪一次，无需周期更新或二次发布。

- `Robot.addAnnotatedOpModeClasses` 先调用父类完成扫描，再按原生模式和名称删除旧 Auto 工厂。此时只能看启动配置，不访问尚未创建的容器。`AutoFactory.hiddenAutos` 只移除已知的旧入口，保留未来的赛季策略。
- M2 保留训练场单点和三桩，历年只有单点。M1 的 `-PpracticeAuto` 没有采用。无选择、旧 ID、未知 ID 和禁用时不得自动运动，不自动选第一项。
- 普通 DS、GUI、无输入和检查菜单的脚本走相同筛选。只有指定的历史场景与 REPLAY 保留旧 Auto。`CourseOpModes` 复用原命令和预览，按模式区分同名 Auto 与 Utility。原八项辨识在 `SysIdOpModes` 中保留独立入口。r2 的实车打包、四项固定练习与三个 SIM 响应项目见下文。
- 训练场和历年场地的更新统一从 FieldAssembly 取布局。改三桩目标只改场地数据或 Choreo 编辑点，驾驶绑定和菜单无需跟着改。

## 其余需求的依赖和恢复位置

| 顺序与边界 | 已有入口与要保留的决定 |
| --- | --- |
| W、R 可以独立排查 | `commands/drive/WheelRadiusCalibration.java` 每拍先核原始四角、航向与有效性。查 `subsystems/drive/Drive.java` 的原始采样契约。R 从 `pathplanning/RoutePlanner.java`、`commands/drive/PathfindToPose.java`、Drive 及日志排查，分别诊断旧候选和时间空档，不修改厂商库 |
| U 和 B 影响菜单、构建与日志 | `scripts/sim/common/sim/SimDriver.java`、`wpilib2027/sim/SimDriver2027.java`、`wpilib2026/SimDriver2026.java`、`opmode/{auto,utility}/`。2027 按模式及名称选，2026 显式拒绝 Utility。保留八项名称与每次单独启动，是否合并重复启动代码单列。B 核对 `build.gradle`、`gradle/simtest.gradle`、`field/FieldConstants.java`、`FieldAssembly.java`、`simulation/robots/combat-a/java/combata/world/WorldOptions.java` 与部署资源。目标是一处默认场地、一个构建，桌面覆盖不改变部署，回放按源布局 |
| S 与 F 分开准入 | 先用训练场原图、局部可见标签和独立活动边界验证短程，不能使用全场远端标签或仿真真值控制。实车需要本车制动与定位依据。红方另查 `field/FieldTransforms.java`、地图、车身余量和所有目标。正式动作从 `opmode/auto/` 用 onGate、waitAt、monitor 接上原根图 |
| T → C → H | 复用 `commands/drive/CharacterizeDrive.java` 与 `opmode/utility/` 的独立启动。按 [旧计划第 9 节](https://github.com/yuhao1118/frc-2027/blob/ecf3c13f0d51dc4fbec557adeb395607a9012fae/specs/20261224-dynamic-pathfinding/plan.md) 复核 DriveConfig、DriveAssembly、DriveIO、DriveIOPhoenix 和 DriveIOSim 的分轴参数、实际控制模式、带符号电流、参考、误差、时效与总线成本。启动选择，不热切，不套用电压增益，不改生成结构。复用 `docs/guidance/{calibration,tuning}.md` 和 frc-calibrate、frc-observe，补操作、外测与逐车交接 |
| P、V 依赖可比数据 | 固定路线在 `src/main/deploy/choreo/` 用官方 Choreo 核查车模和全局、区间、节点约束再求解，保留原档与回放。V 保留接入和核心段、独立验证组和缺测项，真实数据齐备后另立校准需求 |

D/M 预计更新 `src/test/java/frc/robot/{RobotContainerTest,controls/DriverIOGamepadTest,commands/drive/DriveAssistTest,opmode/auto/PracticeRoutesTest}.java`、`src/simtest/java/frc/robot/{drive/DriveScenario,drive/DriveChecks,course/CourseScenarios,course/CourseChecks}.java` 的相关断言，优先复用现有场景。同步 README、部署说明、自动规则、验收指南、坐标配置、日志说明和标准场景。保持跨队手柄协议，不增加依赖、后台线程、物理模型或自制校验脚本。

## r2 对后续任务的具体设计

第一批的 D1、D2、M2、W 沿 r1 实施。下列取舍已在 r2 单独确认。沿用 [r6 计划第 3、7–10 节](https://github.com/yuhao1118/frc-2027/blob/ecf3c13f0d51dc4fbec557adeb395607a9012fae/specs/20261224-dynamic-pathfinding/plan.md) 的设备、坐标、线程与实车限制。

### R · 同格重按

用 5f59bf5f 的起点 (5.00079, 3.99948)、(5.11639, 3.85910) 在同一进程连续请求，改前第二次超时并报 WRONG_START。官方 LocalADStar 的 setStartPosition 仅在格子变化时更新精确起点，setGoalPosition 每次更新。保留一个官方线程。遇到同格旧起点只拒绝，至多用公开接口刷新一次起点再提交原请求。用已经过检查的终点所在格解除起点缓存，再给出当前请求的真实起终点。中间候选也必须过原始端点、位移和全线检查。不能改返回点、放宽 10 cm、延长 1 s 或产生新的驾驶请求。保留 REPLAY 的原始候选，不在回放启动搜索。其余 R 只根据复现证据处理。周期、估计或电流没有直接证据的项在报告逐个保留，不顺手改控制与保护阈值。

**R、W、T 采样复核。** Linux 两次手动样本出现设备读写长停顿后，核对原生遥测回调和主循环的调用次数。各自只批量刷新一次已有信号。转子、转向与航向仍在 DAQ 回调取样，电气和闭环反馈仍在主线程取样。保留原来的每路时间、有效性、设频与缺样处理。没有调整定位、限流、停车或时钟。批量刷新只减少重复调用，能否消除停顿另看实测。

### U、B · 训练入口与部署

- 训练场保持 M2。把四条已核准的固定路线各放到一个 Utility。沿用菜单名和现成的预览、命令、速度限制与取消流程。不把开放档、示例和 Hold 暴露为日常入口。保留原有九个工具的名字及单独启动。选项在初始化时按原生模式和名称注册或裁剪，旧 Auto 只在需用它的场景和 REPLAY 可选。避免把旧 ID 指向同名 Utility。2027 脚本按两者匹配，2026 明确拒绝新模式。
- 一个构建，唯一默认 practice，去掉旧分包。Gradle 的部署与备份共用 stageDeploy，官方地图仍放 pathplanner/navgrid.json。默认场地在一处定义，桌面覆盖与部署隔离，回放由源布局决定。CI 的 teleop 是训练场回归，固定传入 `-PsimWorld=practice`。实车保留原有手动、工具和核准训练能力，未核准的动态入口不能发出运动请求。历年固定路线不凭端点放行。未审过全程车体净距的保留不可用原因。与 r1 的 M 相比，B 会改变实车包默认场地、可见菜单及旧构建参数，因此专门列出。只生成、检查本地包。

### S · 训练场短程

在原桌面入口添加 `-Pcourse=pathfind-short`，普通训练场继续长程。菜单首次发布和装配共用短程选择，短程只显示单目标。Grid 提供校验后的响应时间和减速度，RoutePlanner 计算限加速度和停车距离。复用 practice-pathfind 和 Back，记录短程任务和边界，回放按实际输入恢复。默认摆位 (6.3,3.1,0°)，目标 (9.9,3.1,0°)，只启用 3、4、11、12 号训练标记。车体包络、定位和跟踪余量均从 x=5–11、y=0.8–4.8 m 内扣除。沿用原图和连续校验，缺标签、障碍、边界、重定位、停车空间不满足就拒绝或停车。用模型制动和独立 SIM 实测核对，不能把模型数值给实车使用。实车仅保留待补的放行项。

### T、C、P、H · 试验与回退

- T 在 Utility 加三个独立响应入口，复用底盘资源及已有轮组请求。SIM 做转向 ±15°、±60° 与回中，最多 12 s。直行每次只选一个方向，2 m、最多 1 m/s、8 s，按起步方向投影减速停车。每项故障、越界、断信号、超时或取消均停车。按 r6 §9 的顺序和频率记录带符号电流、实际控制模式、参考、误差、时间和状态。原电压辨识不串联。新增动作默认不准实车运行。
- C 以 T 的电压结果为对照。启动时分轴选择、校验输出单位与增益、许可、整车适用性及读回，禁止热切。只在有可比数据与有效许可时试四种组合，缺条件显式拒绝并给出缺项。电压保持默认，不借用电压参数、跨车参数或用模拟结果批准实车。若无法获得有效候选，交付可验证的准入检查和实测步骤，保留缺失的验证。
- P 用官方 Choreo 重求解固定训练候选，保留历史档和正式样本。比较至少 3 对同条件结果和独立动作。未超过散布、不稳定或退步就保留原解。H 在标定与调参入口给出逐车卡、外测记录、单变量复验与回退。用本次 SIM 填一份判读样例，实车外测保持空白。F、V 按 r1 保留，不开实车、不改厂商依赖。

## r3 合入前设计复审

**2026-12-26 已确认。** 先问下一位队员要改哪个决定。换电机参数只找底盘配置，改试验动作只找对应命令，判断试验是否真的做完则看独立记录。按[实际调用和原始日志](research.md#r3-复核依据)，建议从现有 diff 撤去两个新增文件，不新增替代文件。其余新增文件的取舍如下。

### C · 谁选输出，谁有权拒绝

**先试最小方案。** A、B 继续从生成常量装配，在 `DriveConfig.simulation()` 一律拒绝电流。这能满足今天的启动现状，但会删掉 r2 要求的错车、错轴、错单位、许可、读回和四种组合隔离检查。反过来，原样保留 [DriveControl](https://github.com/yuhao1118/frc-2027/blob/07e1f9b167d25f8c49422c47d5665dedfde5ac9c/src/main/java/frc/robot/subsystems/drive/DriveControl.java) 会让改一次设备回读容差也要进入存放车型参数的 record。建议删其独立文件，保留以下有调用者的部分。

| 从使用处看 | 拟使用的现有位置 | 具体取舍 |
| --- | --- | --- |
| `SimMain.main → DriveConfig.simulation()`，`Robot.configsFor → recordMetadata` | [DriveConfig](../../src/main/java/frc/robot/subsystems/drive/DriveConfig.java) | 保留 `control()`，嵌套只表达两轴请求的 `DriveControl`。平铺到根 record 会把四个输出字段带到每个车型构造点，还得自己拼日志。保持简单类名、分量名与次序，核对 `RealMetadata/DriveControl` 原文。SIM 选项只在配置入口读，实车和 REPLAY 不读。 |
| `sim.control.check(SIM, sim)` 和 `control.check(mode, config)` | 改为 `config.checkOutputs(mode)` | 用配置自身核对车辆、模式、轴、电机、标定版本、批准位、A 单位、有限增益、峰值和 FOC 请求。SIM 显式选项须在框架启动前报出具体缺项，直接装配也要拒绝错误配置。共用检查，保留两个入口，去掉把所属配置再传给子对象的写法。 |
| `CurrentGains`、`Axis` | 限在底盘配置和同包装配使用 | 不生成候选表、审批服务或新的运行模式。候选需携带原始归属，若从目标配置反填就无法检出跨车或轴互换。仅凭两个字段的位置也查不出互换。审批位是参数约束，不能授予设备许可。`CharacterizeDrive.Options.Axis` 属于上层开环命令，底盘不反向导入命令。生产仍无候选。 |
| `DriveAssembly.modules → module` | [DriveAssembly](../../src/main/java/frc/robot/subsystems/drive/DriveAssembly.java) | 建设备前核对模式与车型，逐角复制生成常量，保留 SIM 耦合处理、原生电压基线、打滑电流和转向限流。把 `CurrentGains.slot()` 的厂商对象构造移到这里。Phoenix 的 `with…` 会改原对象，共用一个可写副本会污染下一轮装配。 |
| `readConfiguration → readMotorSetup` | [DriveIOPhoenix](../../src/main/java/frc/robot/subsystems/drive/DriveIOPhoenix.java) | 由 IO 统一核对输出类型一次。逐台保留许可状态、读回状态、正负峰值、Slot0 各项、静摩擦符号与量化容差。电流回读分别核对核准值和实际下发副本。直接从候选字段读取核准值，避免同一个 Slot0 构造错误同时污染下发值与预期值。电压沿用原回读策略。保留可用合成数据验证的纯比较，无需新建设备。 |
| `Drive.closedLoopFeedbackReady` 和 `DriveIOPhoenix.updateInputs` | [DriveIOInputs](../../src/main/java/frc/robot/subsystems/drive/DriveIO.java#L93) 的 `feedbackValid` 旁统一八台实际模式的匹配 | 前四台 Velocity、后四台 Position。电压允许原有两种报告，电流仅接受对应 TorqueCurrentFOC。只读已记录输入，REPLAY 可重算。两处启用检查的时机不同，各自决定何时检查，禁止把 Phoenix 设备对象交给命令。 |

**分轴补充。** 原 `config.drive().motor()` 用于行走模型，不能证明另一轴或 B 车身份。按[已有证据](research.md#r3-电机身份)区分 SIM 两轴、A 车行走与未知轴。未知轴即使收到带批准位和同名型号的候选也拒绝，报明车型、轴与型号未核实。不从电机控制器型号或转速反推，不增设审批体系。

**首拍复核。** `stop()` 重置闭环计时后，运行期 IO 还没有正在跟踪的闭环。按本版“反馈时效立即检查”的约定，`Drive` 在电流模式的速度请求、定角和锁轮下发前都检查已记录反馈，用 `canCommandModules()` 复用响应动作的 `closedLoopFeedbackReady`。首拍不要求已处于目标模式，失效时停在 Idle。已进入闭环后的模式延迟与 IO 故障锁存不变。电压常规驾驶、开环辨识和历史回放不增加反馈前置条件。

**哪些状态不能合并。** `controllerSetup` 是逐设备诊断。`setupVerified` 反映启动读回，普通电压下读回未确认会挡住响应试验，沿用原来的日常驾驶策略。电流启动还必须通过全车核验。`closedLoopSince` 标记首次闭环下发，切换后的 100 ms 只宽限模式更新，32 路时效、状态和频率立即检查。`controlFault` 在运行中锁存到重启，停车重置计时不会清故障。保留 `DriveModel.proLicensed` 的既有访问器和请求含义，不用它替代逐台许可。

### T、W · 从驾驶站读到停车

| 新增文件 | 若沿用旧结构 | 结论 |
| --- | --- | --- |
| [CourseOpModes](../../src/main/java/frc/robot/opmode/auto/CourseOpModes.java) | 恢复四个只差注解和路线的文件，或把它们并入仍服务旧 Open 路线的 `PracticeAuto` | **保留**四个嵌套入口。用原生注解区分模式与同名历史 ID，共用 `PracticeAuto` 的预览和执行。新固定训练只改这组登记。 |
| [SysIdOpModes](../../src/main/java/frc/robot/opmode/utility/SysIdOpModes.java) | 八个文件各写一次调度，或者自行注册 ID | **保留**八个注解入口。只把 `Options(mode, axis, direction)` 交给 `CharacterizeDrive`，斜坡、电压和时限各有唯一实现。 |
| [ResponseOpModes](../../src/main/java/frc/robot/opmode/utility/ResponseOpModes.java) | 并入 SysId 的父类，给实车保留的类引入桌面命令引用，还要为打包加例外 | **保留**三个入口与独立打包边界。`start → new DriveResponse(…, container.navigationGrid(), …)`。保留只读地图访问，避免交出可提交搜索的 planner。实车包继续排除这组入口和命令。 |
| [DriveResponse](../../src/main/java/frc/robot/commands/drive/DriveResponse.java) | 给开环 `CharacterizeDrive` 增加目标角、行程、精定位、走廊和反馈判断，或让三个 OpMode 各写故障出口 | **保留**单个闭环命令。开环按时间输出电压，闭环按实测角度和起步轴位移给轮组目标。只共用已有 Drive 资源、原生调度和到位计时。 |

建议按以下顺序读写 `DriveResponse`。

1. `Test → Maneuver`，变量用 `maneuver`，保留 STEER、FORWARD、REVERSE 和 `Response/Test` 原文。`sign` 改为 `travelSign`，`timeout` 标秒。一个动作同时约束方向和时限，拆成两个布尔会容许“定角后退”。无需再建动作类或试验状态枚举。
2. `run` 冻结起点和启动时刻，检查模式、定位、静止和走廊。`roomToStop → hasClearCorridor`，保留按起步坐标变换的 `point`、横向三条线与停车余量。定角没有纵向行程，仍须验证原地空间。`stationary` 看车身，`Drive.anglesSettled` 看四轮半圈等效角和轮速，不能互相代替。
3. 保留 `while (step()) coroutine.yield()`，与辨识和轮径相同。`step` 表示推进一拍，只有仍需下一拍才返回 true。一次读钟，用 `now` 检查反馈，用 `elapsed` 判断时限。先拒绝失效、越界和异常速度，再分到 `steer → runAngleSequence` 或 `travel → driveStraight`。`stage → angleIndex` 只供定角。沿用原拍切步、最后一拍不再发目标。
4. 删除有副作用的 `stable()`，像 `DirectDriveToPose` 和 `AssistDriveAlongLine` 一样调用 [DriveCommands.stableSince](../../src/main/java/frc/robot/commands/drive/DriveCommands.java#L110)。连续 0.15 s 由试验自己判断，离带和换步重置为 `NaN`。删除始终返回 false 的 `finish(reason)`，在各终止分支写明结果并返回 false。`onExit` 统一停车，随后 `onCancel` 可覆盖为 CANCELLED。保留单一结果和已有日志，避免再维护一份结束标志。
5. 轮径继续经 `Drive.wheelSample(now) → WheelRadiusCalibration.measure`。`WheelSample` 同时携带同拍时间、原始航向和两组四轮拷贝。散取最新航向与前批轮转数会混拍。`initial` 保留累计起点，`last` 拒绝重复时间并解开跨零角，累计量和超时分别保留。`result()`、`radiusMeters()` 供普通测试断言，数组返回副本。无需共用闭环命令的状态机。

### M、B、S、R · 场地、制动和同格重按

| 现有选择 | 复用推演与建议 |
| --- | --- |
| [field.properties](../../src/main/navigation/field.properties) | **保留**。`build.gradle → stageDeploy` 在 Java 运行前选图，`gradle/simtest.gradle` 允许覆盖，`FieldConstants.defaultField()` 在运行时读取同一资源。只留 Java 常量会让构建另抄默认值，反过来也要再生成 Java 输入。两处 Gradle 的合法年份列表可在新增年份时一起收拢，此轮不改构建和 #29 的超时配置。 |
| `Robot.addAnnotatedOpModeClasses → AutoFactory.hiddenAutos` | **保留**。父类扫描后立即发布，等到容器构造才过滤已太迟。`selectedLayout/selectedShortCourse` 是发布前的启动选择，`FieldAssembly.shortCourse()` 是装配或回放恢复的事实。继续区分 schema 3 和历史输入。普通训练场留单目标、三桩，短程和历年仅单目标。2027 SimDriver 走 Utility，2026 继续拒绝。 |
| `WorldOptions.shortCourse`、`Exercise.RESPONSE` | **保留**。短程是同一张训练图的局部范围。复用 `PracticeStart` 会让 `Practice`、`ArenaScenario` 等枚举遍历把它当有固定场地标线的训练。响应默认摆位 (4,2,0°) 与一般驾驶不同。保留默认短程 (6.3,3.1,0°) 及显式摆位优先级。`WorldOptions` 先取默认再覆盖的两行可在下一次修改摆位时归入 `WorldAssembly.defaultStart`，本次不更动仿真装配。 |
| [Grid.Braking](../../src/main/java/frc/robot/field/FieldAssembly.java#L396) | **保留成对参数，改分量名**。`shortGoal`、`shortBounds` 和 `shortBraking` 来自同一份 [practice.properties](https://github.com/yuhao1118/frc-2027/blob/28880c835316c942b8f18e8772994b4f49ddace3/src/main/navigation/practice-v3/practice.properties)。`3.0 m/s²` 和 `0.10 s` 一起校验、一起生效，数组下标易颠倒，两项哨兵值还要额外表示缺失。沿用仅短程有值，`deceleration → decelerationMetersPerSecondSquared`，保留 `responseSeconds`。Grid 不计算限速或停车距离。 |
| [RoutePlanner](../../src/main/java/frc/robot/pathplanning/RoutePlanner.java#L445) | **保留分工，统一跟偏余量**。`accelerationLimit` 取能力与短程减速度的较小值，`brakingDistance` 单独计算响应路程和制动路程。`shortCourseSpeed → maxShortCourseSpeed` 建轨时另预留跟随修正，`canBrake` 运行时核对实际请求。停车净距为 `EDGE + 0.05 m`，规划净距再加 `TrajectoryConstants.MAX_TRACKING_ERROR_METERS`。从 [PathfindToPose](../../src/main/java/frc/robot/commands/drive/PathfindToPose.java#L415) 移入原 0.25 m，消除两处可能分开变化的数值。独立 `PathClearance` 保留自己的几何核算。 |
| `validateCandidate → checkCandidateAndRefreshStaleStart` | **改名并保留一次尝试**。`checkPoints` 只判断。收到 WRONG_START 后还会切换搜索起点再恢复，原候选仍拒绝。`refreshedStart → startRefreshAttempted`，调用前置位，每次提交重置。失败也消耗一次，不能用可被下一条候选覆盖的 `rejected` 推断。在同格刷新、起点漂移和多段起步三处共用 0.05 m 起点漂移限值，和同数值的定位余量分开。 |
| `DriveCommands.lateralOverride`、`GatedTrajectoryFollower.Result.referenceSpeedMps` | **保留**。沿线接管用原始杆量在目标横向的投影，不能从死区、平方和慢速处理后的速度反推。跟随器跨门时已推进下一时相，按 `sampledPhase` 记录本拍参考速度可区分原轨迹、反馈修正和物理执行。保留原消费点与 #29 的评分口径。 |

### T、W、H · 试验输入、判读和交接

| 新增文件 | 放回现有结构会怎样 | 建议 |
| --- | --- | --- |
| `CalibrationScenarios.java` | 仅一段选择 Utility、等待精定位和启动的流程，现有 [DriveScenario](../../src/simtest/java/frc/robot/drive/DriveScenario.java) 已负责向同一底盘发送驾驶站输入 | **并入 DriveScenario**。共用启动步骤，分成等响应结束与 0.45 s 中止辨识两个动作。`SimScenario` 显式配对动作和判读，去掉 `name.endsWith("-cancel")`。场景名不指挥机器人。 |
| [CalibrationChecks](../../src/simtest/java/frc/robot/drive/CalibrationChecks.java) | 并入 `DriveChecks` 会把 32 路反馈、响应分段和辨识电压混入断连与耐久判读。直接复用命令会把同一错误带到验收 | **保留独立判读**。登记时为三项响应分别给出 0、+2、−2 m，为两项辨识给出预期轴。去掉 `option.contains("Steer")` 和未知项默认为前进。补[定角与正反稳速判据](test-plan.md#r3-拟验收范围)。不读生产判定函数，不另写验收器的单测。 |
| [DriveUtilityFixture](../../src/test/java/frc/robot/commands/drive/DriveUtilityFixture.java) | `FakeDriveIO` 已会记录请求，但不负责暂停时钟、启动 Utility、调度顺序和恢复。删掉夹具会在三套命令测试中重写 | **保留并缩小**。只共用调度生命周期、`Sensors` 对 `FakeDriveIO` 的委托、请求计数和故障注入。用现有输入回调先填本试验的有效样本，再叠加指定失效。让具体测试决定首个 tick 前所需样本，不给所有测试伪造响应反馈或重置位姿。 |
| `WheelRadiusCalibrationTest.java` | 已重复了一套 `Sensors`、启动、`tick` 和关闭；整车成功路径无法逐拍制造九路错时 | **删除重复装配，保留测试**。复用夹具。本类持有转数、舵角、航向、九路时标和中断注入，保留首拍和故障拍的写入次数断言。 |
| `DriveResponseTest.java`、`CharacterizeDriveTest.java` | 合成一个参数化类需按开环与闭环分支创建两种完全不同的输入和预期 | **分开保留**。前者设置 (4,2) 与响应信号，覆盖三种动作、超时、越界和信号失效。后者只核对八种电压曲线、截止和取消，不依赖响应起点。 |
| `DriveControlTest.java` | 改用 `DriveIOSimTest` 会依赖仿真设备许可，也难以隔离故意错误的读回 | **保留原测试文件**，对应嵌套配置和装配入口。调整调用，补审批、版本和副本同时写错的反例。仍用原 JUnit 入口。 |
| [drive-validation.md](../../docs/guidance/drive-validation.md) | 全并入 `calibration.md` 的现场卡会把 SIM 操作和现场许可混在一起。平均拆给三篇指南又要来回拼逐车表 | **保留一张短卡**。保留停机条件、一次一项的入口、定角与有符号稳速判据、三对复测与独立复验、缺参拒绝示例、SIM 样例、交接和十次空白外测。删去重复的短程边界说明、辨识步骤、采样规则、通用调参和准入解释，分别链接到场景表、标定、日志、调参和 CTRE 指南。复用现有锚点，不改 #29 也在维护的通用入口。 |

原任务的五份方案文档继续跟踪历次批准。`report.md` 与三张 AdvantageScope 截图分别承载原结论和当次观测，保留原证据，不将旧结果改写成 r3 通过。

### r3 最小改动目录

以下是 r3 确认的实现范围。共 26 个现有路径，M 修改 24 个，D 撤去本 PR 新增的 2 个。按分轴配置、试验与判读、短程规划三组分别验证。保留的类型在原文件内调整，不另建包或公共基类。

```text
docs/guidance/
├─ M ctre-integration.md                改指配置、装配和回读入口
└─ M drive-validation.md                缩为操作和交接卡
src/main/java/frc/robot/
├─ subsystems/drive/
│  ├─ D DriveControl.java               拆回下列现有职责
│  ├─ M DriveConfig.java                车型、两轴选项与适用性
│  ├─ M DriveAssembly.java              模块副本、Slot0 与限值
│  ├─ M DriveIOPhoenix.java             逐台读回与运行保护
│  ├─ M DriveIO.java、Drive.java        共用输入模式检查，保留回放
│  └─ M AGENTS.md                       修正旧文件引用
├─ commands/drive/
│  ├─ M DriveResponse.java              明确动作、连续计时和退出
│  └─ M PathfindToPose.java             读取共用跟偏阈值
├─ M opmode/utility/ResponseOpModes.java 调整动作类型
├─ M field/FieldAssembly.java           明确制动参数单位
└─ pathplanning/
   ├─ M RoutePlanner.java               停车、规划余量和一次刷新
   ├─ M TrajectoryConstants.java        跟偏限值唯一来源
   └─ M AGENTS.md                       补短程仅单目标的例外
src/simtest/java/frc/robot/
├─ M SimScenario.java                   五项输入和预期显式配对
└─ drive/
   ├─ D CalibrationScenarios.java       并入现有驾驶场景
   ├─ M DriveScenario.java              两类 Utility 输入
   └─ M CalibrationChecks.java          四轮到位和带方向稳速
src/test/java/frc/robot/
├─ M subsystems/drive/DriveControlTest.java  适用性、许可、读回反例
├─ M field/FieldGridTest.java           对齐单位名，保留独立数值
└─ commands/drive/
   ├─ M DriveUtilityFixture.java        公共周期、故障注入和清理
   ├─ M DriveResponseTest.java          响应样本与摆位
   ├─ M CharacterizeDriveTest.java      显式准备首拍，保留八种激励
   └─ M WheelRadiusCalibrationTest.java 复用夹具，保留九路原始批次
```

另外在本目录按实回填验证。与 #29 直接重叠的计划改动只有 `SimScenario.java`，保留它的调参注册。暂不改 Gradle、世界装配、`Robot`、`RobotContainer`、`AutoFactory`、`FollowTrajectory`、菜单测试预期或评分脚本。若叠加检查发现行为冲突，先呈现具体差异再决定范围。

## r4 场地定义和通用规划

**2026-12-26 已批准。** 对照 [#27 r3](https://github.com/yuhao1118/frc-2027/tree/28880c835316c942b8f18e8772994b4f49ddace3) 与[来源和实图](research.md#r4-从哪里来的限制)。上面的 r2、r3 保留当时的判断。下面替换 S 的软件准入、B 的装配分工以及 C 的人工诊断方案。

### 短程就是换个终点

驾驶员仍用 `-PsimWorld=practice -Pcourse=pathfind-short`。SIM 从 (6.3, 3.1, 0°) 摆车，目标为 (9.9, 3.1, 0°)，只装 3、4、11、12 号标签。自动和 Back 走同一条单目标流程。短程和长程位于同一实体训练场，复用 `practice-v3/navgrid.json`。不用另一张人为封边的图。以后真实障碍或场地尺寸变了，用相符的布局、地图和物理几何。

| 位置 | 方案 |
| --- | --- |
| [RoutePlanner](https://github.com/yuhao1118/frc-2027/blob/28880c835316c942b8f18e8772994b4f49ddace3/src/main/java/frc/robot/pathplanning/RoutePlanner.java#L146-L221) | 构造器直接 `limits = TrajectoryConstants.navigationLimits(drive, config)`。删除 `SHORT_*`、`accelerationLimit`、`brakingDistance`、`maxShortCourseSpeed`、`canBrake`、短程专属角点豁免、受限格和短程分支。所有场地共用原有凸角与窄道判断、LocalADStar、候选校验和建轨。 |
| [PathfindToPose](https://github.com/yuhao1118/frc-2027/blob/28880c835316c942b8f18e8772994b4f49ddace3/src/main/java/frc/robot/commands/drive/PathfindToPose.java#L324-L341) | 删当前速度、目标速度两次制动外推和 `INSUFFICIENT_BRAKING_SPACE`。保留 `BLOCKED_SHORT_SEGMENT`，这里的 short 指距离不超过 0.40 m 的近点直连，仍需查线段穿障。仅命令再读 0.25 m 跟偏阈值时收回命令。保留定位、拒绝、取消、接管、跟偏、断连、超时、稳定到位和退出停车。 |
| [FieldAssembly.Grid](https://github.com/yuhao1118/frc-2027/blob/28880c835316c942b8f18e8772994b4f49ddace3/src/main/java/frc/robot/field/FieldAssembly.java#L387-L470) | 删 `Braking`、短程制动参数、矩形和以 `braking != null` 判断课程的办法。课程身份由启动选择及回放记录决定。旧参数不再参与计算。 |
| [验收](https://github.com/yuhao1118/frc-2027/blob/28880c835316c942b8f18e8772994b4f49ddace3/src/simtest/java/frc/robot/course/PathfindChecks.java#L356-L388) | 撤下 `pathfind-boundary` 虚拟越界拒绝场景及注册、[虚拟矩形](https://github.com/yuhao1118/frc-2027/blob/28880c835316c942b8f18e8772994b4f49ddace3/src/simtest/java/frc/robot/course/PathClearance.java#L110-L122)、停车距离外推和专属 3 m/s² 断言。保留实体障碍、真值净距、终点速度、行程、盲区与接管检查。原“必经南侧”的虚拟限制取消，仍验证确实绕过中央岛。 |

原生地图处理静态占用，`PathConstraints` 和 `GoalEndState(0, …)` 参与时间参数化。沿用 main 已有的 `stoppingSpeed`、`brakingSpeed` 与过门稳定性校验。它们是所有路线的跟随条件。另造制动策略、给小场设置约束区或把旧公式搬进 Field 都会保留用户已撤销的行为。移除后**不再保证**轨迹或任意时刻的停车位置落在旧胶带矩形内。

### 三桩由训练任务提供条件

若只删短程分支，[规划器](https://github.com/yuhao1118/frc-2027/blob/28880c835316c942b8f18e8772994b4f49ddace3/src/main/java/frc/robot/pathplanning/RoutePlanner.java#L587-L613) 仍会解释 `practice`、三根软桩、矩形、车宽和八个切向。把软桩写入公共原图会误伤其他练习。只用动态障碍又无法检查两点之间擦桩或切角。复用现有 [PracticeRoutes](../../src/main/java/frc/robot/opmode/auto/PracticeRoutes.java) 和 `Request`，不新增规划器子类、场地策略接口或搜索线程。

```java
// 通用规划器只收路线本身需要的条件。下列是签名草图。
record Request(String name, String layout, List<Point> points,
               List<Rotation2d> tangents, List<Translation2d> excludedCells,
               BiPredicate<Translation2d, Translation2d> allowsSegment) {}

// PracticeRoutes 在 AutoFactory 预热时组装一次，普通单点完全不走这里。
static Request threePost(Grid grid, List<Point> gates)

// RoutePlanner 的通过判据与练习名称无关。
boolean canTraverse(Request request, Translation2d a, Translation2d b) {
  if (!map.isSegmentFree(a, b)) return false;
  return request == null || request.allowsSegment().test(a, b);
}
```

- 只给 `Request` 加切向表和线段判据也能表达全部几何，但每次提交搜索都要重扫地图才能算出排除格。这里保留已有的开局预计算，将排除格从规划器成员移到同一份任务。三个列表在构造时冻结，线段判据只读冻结数据，不能读取真值、设备或时钟。
- `PracticeRoutes.threePost` 从本次记录的练习参数取软桩、边线与切向。保留原精确点到线段距离、车体净距和八门数量校验。用同一个线段判据检查格心到自身，开局生成排除格。任务数据只读，缺参数或方向数不符就拒绝三桩，不退化成无约束路线。
- `RoutePlanner` 去掉 `local`、桩坐标、边线、`EDGE`、`insideCourse` 与练习名判断。提交搜索只叠加任务给出的格子。连续检查先查原图，再查任务允许的线段。非空切向表与点数一致时用于出门及绕行衔接。普通多点构造沿用空列表、无附加线段限制。单点不带 Request，维持现有路径。保留全部过门动作与失败停车。
- 不让任意调用方用错任务组合。由 `AutoFactory` 按本场资格创建，完整训练才有三桩。`DriveResponse` 仍要求完整训练场与试验净空。二者通过场地和课程身份判断，不能用删除后的制动数据判断。`practice-pathfind` 是既有 DS 与回放 ID，本轮不改名、不改 OpMode。

### 一场一份定义

现有 `Season` 已能列三届比赛，但新增一年还得改两份 Gradle 名单，训练场加载、标签筛选和资源目录选择也写在 [FieldAssembly](https://github.com/yuhao1118/frc-2027/blob/28880c835316c942b8f18e8772994b4f49ddace3/src/main/java/frc/robot/field/FieldAssembly.java#L31-L125)。每年加一个 Java 类再注册到枚举会多维护一份名单。建议沿用现有四份属性文件，移到与 `field` 包同名的资源目录。用 `FieldDefinition` 替换 `Season`，不建第二套注册表。保留顶层 `src/main/navigation/field.properties` 作为唯一默认选择。

```properties
# src/main/resources/frc/robot/field/2025.properties
layout=REEFSCAPE
wpilib=FRC_2025_REEFSCAPE_WELDED
flip=rotate
nodeMeters=0.3
goal=7.25 4.05 0
open=2.25 4.05
blocked=4.49 4.03 3.2 4.105
```

```java
// FieldDefinition，按 world 安全查同名资源，历史输入按布局 ID 恢复。
static FieldDefinition forWorld(String world, String course)
static FieldDefinition forLayout(String layoutId, String course)
Field loadField()
Flipper flipper(Field field)

// FieldAssembly 保留装配入口，按本次记录选择定义。
static FieldAssembly start(Mode mode)
static Grid loadGrid(Mode mode, FieldAssembly layout)
```

这里的 `course` 是场地日志中的课程选择，普通布局为空，Schema 3 使用 `pathfind-short`。不把固定训练项目名 `sprint` 等当成新布局。`loadField()` 每次独立建图，调用方不用传短程开关。

1. 年度文件明确 WPILib 围栏版与换边。2024 用 `mirrorX`，2025、2026 用 `rotate`。训练文件用自定义原生布局资源、`layout=practice-v3`、`flip=rotate`，保留普通目标、短程目标、局部可见标签和三桩数据。不复制地图、坐标或年度枚举。非训练定义不接受短程选择。`FieldDefinition` 管加载与参数校验，`FieldAssembly` 管启动记录、换边安装与恢复、地图校验。未知身份和版型拒绝，缺图、错图、坏目标只让导航不可用。
2. Gradle 和 Java 只认 `practice` 或四位年份，先验键名再查同名资源。年度图按年份目录，训练图按定义内的版本标识。去掉两份年度白名单，部署继续只下发选中地图、核准的固定轨迹和相应备份。桌面可读全部核对源图，实车包保留默认定义及必需布局。`WorldAssembly` 通过同一定义**另建**真值布局，保留与机器人布局的独立比对。传给视觉的仍为原生 `Field`。
3. `FieldAssembly.loadGrid` 处理 `MapInputs` 后，将本次的目标与几何参数冻结为只读数据。`Grid` 保留静态几何和目标查询，`grid.definition()` 供 `PracticeRoutes.threePost` 读取本次定义中的桩位、边线与切向。不公开可变数组，不另存第二份 `Properties`，任务不再读磁盘。`Grid.matches` 同时比布局和课程时，可用于完整训练资格判断。
4. 保持 `FieldAssembly.selectedLayout`、`selectedShortCourse`、`PRACTICE`、`layoutId`、`shortCourse`、`legacyPractice` 及菜单初次发布时序。`WorldOptions.shortCourse` 还被 #29 的客户端识别。回放先还原 `Field`，无键沿用旧 Welded 及其换边行为，Schema 1 旧档、2 普通、3 局部标签均可读。地图 v0 沿用对应旧目标，v1 按 `Json/Practice/Matched` 读取原图和参数。历史 `shortBraking/shortBounds` 只作为旧证据。旧短程控制输出允许按新通用约束变化，逐拍复原旧行为用 `28880c8`。
5. **换季边界** 已有定义只改顶层 `world`。WPILib 已提供该场地且支持其换边时，机器人端新增 `field/<年>.properties` 和 `navigation/<年>/navgrid.json` 即可识别，切换默认另改一个值。完整物理场另需 `simulation/fields/<赛季>/` 实物几何、[SeasonGeometry](../../simulation/fields/seasons/SeasonGeometry.java) 的入口和独立验收样本。标签布局不包含碰撞实体。此次不引入插件发现、按字符串反射构造或空场兜底。

### 额外发现与建议

| 实际调用 | 取舍 |
| --- | --- |
| [ControlBindings](https://github.com/yuhao1118/frc-2027/blob/28880c835316c942b8f18e8772994b4f49ddace3/src/main/java/frc/robot/controls/ControlBindings.java#L80-L85) → [FieldTransforms.alignmentPose](https://github.com/yuhao1118/frc-2027/blob/28880c835316c942b8f18e8772994b4f49ddace3/src/main/java/frc/robot/field/FieldTransforms.java#L29-L31) → [FieldConstants](https://github.com/yuhao1118/frc-2027/blob/28880c835316c942b8f18e8772994b4f49ddace3/src/main/java/frc/robot/field/FieldConstants.java#L30-L32) | **已确认的驾驶行为**。当前年度场也会使用训练点 (3,3,0°) 与 0.60 m 接近距，直达命令只查场内。建议仅在训练定义声明这组数据。`RobotContainer` 将已有布局交给初始化绑定，`forAlliance` 仍只换边一次。未配目标时不安装 POSE 和 LATERAL，[DriverControls](https://github.com/yuhao1118/frc-2027/blob/28880c835316c942b8f18e8772994b4f49ddace3/src/main/java/frc/robot/controls/DriverControls.java#L64-L116) 同时忽略这两个输入，防止占住 Back 或保向。旧年度日志中若按下这两个按钮，重算会改变。用户已确认本项调整。 |
| 视觉、底盘定位、场地相对驾驶、仿真 core 与 devices | 使用注入的布局或物理端口。保留本周期定位、联盟和失效处理。未发现需要迁出的训练路径规则。 |
| `WorldOptions/WorldAssembly` 的起点、`simulation/fields` 的几何、`ArenaChecks/PathClearance` 的年度实物预期 | 保留场景装配和独立验收。用待测属性反推期望会让放错图也通过。移除 `Season` 枚举时，物理检查按独立维护的年度样本取预期。 |
| `AutoFactory/PracticeRoutes`、`DriveResponse`、CI、`scripts/sim` | 练习是否提供给驾驶员、试验场地资格、显式 practice 回归、驾驶站 API 版本适配各有实际消费者。保留原入口和限制，不按字符串出现次数删代码。 |

### Phoenix 的回读保留到哪一步

[DriveIOPhoenix:100–223](https://github.com/yuhao1118/frc-2027/blob/28880c835316c942b8f18e8772994b4f49ddace3/src/main/java/frc/robot/subsystems/drive/DriveIOPhoenix.java#L100-L223) 的工作分成设备读取、准入判断和人读诊断。优先删没有消费者的逐台明细。只换 `formatted` 虽能缩短源码，成功时仍输出整套配置。直接跳过电压读回会让响应试验失去真实前提。

- **精简成功日志**。保留 `ControllerSetup` 的八台顺序与字符串类型。旧日志仍能读，依赖成功行内明细的外部工具需要调整。正常只记 ID、选定输出和核验结果，如 `ID=1 Voltage OK`。读回超时就记返回码，校验不符才记相关实测值。去掉每次成功时的完整 PID、峰值、两组传动比和反向拼接。传动比和反向本来就没参与此处的放行。普通电压无需为这段诊断单独取 Pro 信号，实际电压模式和原生 FOC 回退仍由运行反馈判断。电流请求逐台读取有效许可，失败保留设备 ID 和原因，构造失败不能依赖后续日志。
- **保留回读**。启动每台刷新一次，只有首次 `RxTimeout` 重试一次。`SetupVerified` 保留全车结果，电压未确认仍可普通驾驶但禁响应。任一轴用电流时全车均须核验。`ControlFault` 保留运行故障锁存。配置、许可、实际模式和反馈时效不能互相代替。保留原有 32 路反馈、首拍保护、模式切换宽限、停机及 REPLAY 行为。
- **校验逐项去重**。`readMotorSetup` 只做一次读、一次判断和一次诊断。`checkMotorSetup` 保留纯函数和现有分轴选择。输出类型不符立即拒绝。读回失败先按是否为电流决定抛错或返回 false，不再继续解读失败结构。电流逐项对核准值包含正反峰值、I/A/G 零值及静摩擦符号，所有轴再核对实际 Slot0 和下发副本。两处共用同一个数值容差函数。避免抽取新配置对象或把两个独立校验折成一次。保持 `checkMotorSetup(control, index, output, requested, licensed, status, actual)`，硬件访问留在调用者。
- **不改 DriveAssembly**。例如副本与设备都把 P 写成 777，二者相等仍不符合核准值。反之设备保留上一次正确配置也不能掩盖错误副本。复用 `currentSlot` 生成独立期望会让相同映射错误通过。保留 [DriveControlTest](https://github.com/yuhao1118/frc-2027/blob/28880c835316c942b8f18e8772994b4f49ddace3/src/test/java/frc/robot/subsystems/drive/DriveControlTest.java#L315-L389) 的反例。不新增审批或硬件能力，不宣称启动提速。

### r4 预计目录

```text
M build.gradle、gradle/simtest.gradle       共用场地资源查找、打包和场景资格
src/main/
├─ navigation/
│  ├─ = field.properties                    唯一默认 world
│  └─ = {practice-v3,2024,2025,2026}/navgrid.json
├─ resources/frc/robot/field/
│  ├─ R practice.properties                 来自 navigation/practice-v3/practice.properties
│  └─ R {2024,2025,2026}.properties         来自各年 navigation/<年>/practice.properties
└─ java/frc/robot/
   ├─ field/
   │  ├─ R Season.java → FieldDefinition.java  按资源解析布局、换边和目标
   │  ├─ M FieldAssembly.java                启动、地图、回放，去掉具体几何与制动
   │  └─ M FieldConstants.java、FieldTransforms.java  去掉年度名单与固定训练点
   ├─ pathplanning/
   │  ├─ M RoutePlanner.java、TrajectoryConstants.java  回到全场通用约束
   │  └─ M AGENTS.md                         更新规划与任务分工
   ├─ commands/drive/
   │  ├─ M PathfindToPose.java               去掉虚拟停车空间检查
   │  └─ M DriveResponse.java                按身份保留试验资格
   ├─ opmode/auto/
   │  ├─ M PracticeRoutes.java、AutoFactory.java  在预热时组装三桩条件
   │  └─ = 各 OpMode                          不改菜单和 ID
   ├─ M RobotContainer.java、controls/{ControlBindings,DriverControls}.java  按目标可用性安装对位
   └─ subsystems/drive/
      ├─ M DriveIOPhoenix.java               精简启动回读与诊断
      └─ = DriveAssembly.java、DriveConfig.java
M simulation/robots/combat-a/java/combata/world/{WorldOptions,WorldAssembly}.java
M src/simtest/java/frc/robot/SimScenario.java
M src/simtest/java/frc/robot/course/{PathClearance,PathfindChecks,PathfindScenarios}.java
M src/simtest/java/frc/robot/drive/ArenaChecks.java
M src/test/java/ 下 field、pathplanning、commands/drive、controls、subsystems/drive、combata/world 的现有测试
M src/main/deploy/README.md、simulation/fields/practice/README.md、docs/guidance/ 与 docs/reference/ 的相关说明
```

`R` 为迁移，`M` 为拟修改，`=` 为重要的保留项。无需新增规划器、注册层、验收框架或地图副本。`FieldDefinition` 替换既有年度枚举。两项对位的接线和仲裁同时调整。#29 必须在独立目录复查重叠文件，不能直接改它的分支。

## r5 短程终点朝向候选

**2026-12-26 已批准，补充 r4。** 用户要求小场地只用对应地图与通用规划。r4 已按此移除特判，[整车对照](report.md#短程偏差)显示原 0° 终点末段没有视觉纠偏。保持原目标坐标 (9.9, 3.1)，只把训练任务的最终车头改到 −45°。车头向场地 +X 右偏 45°，后镜朝向左后方的 12 号标签。这是同一个 `shortGoal` 的第三个值。用户已单独确认终点朝向调整。

- 现有普通训练与年度场、起步摆位、局部四标签、地图、通用速度与加速度、控制、定位、所有故障停车和整车容差不动。不引入视觉追踪、动态切换朝向、自动重试或额外校正逻辑。转动车头后仍然存在滑移，需要可用视觉。此提议不解决所有无视觉区的里程计误差。
- 仅改 [practice.properties](../../src/main/resources/frc/robot/field/practice.properties)、[独立整车期望](../../src/simtest/java/frc/robot/course/PathfindChecks.java)、[资源反例](../../src/test/java/frc/robot/field/FieldGridTest.java)、[八起点建轨](../../src/test/java/frc/robot/pathplanning/RoutePlannerTest.java)及对应操作说明。保留旧输入的 0°，从日志读旧目标。保留本版失败证据。若要求朝向 0°，则保持 r4 未通过的状态，另审车辆可用轮力依据。
- 验收必须复跑短程 Auto、Back、原边界点、±10°、盲区、取消、旧样本与新样本回放。沿用稳定停车后 650 ms 的 30 mm、1.5° 与速度、真值扫掠、接管判据。普通场和年度场应保持原行为。若未通过，不继续更换参数凑结果。

## r6 只在负责的地方判断

2026-12-26 用户明确批准直接实施。在 [r5](https://github.com/yuhao1118/frc-2027/tree/8db28d8983742bd1a949d1994fd4fd43a878732b) 上以 `origin/main...HEAD` 全部差异为范围，按打包、启动、调度与退出顺序判断同一条件能否在两次读取之间变化。延续 r1–r5。保留未核准轴拒绝电流、SIM/REPLAY 资源隔离和 −45° 终点。

- `build.gradle` 已排除响应入口、命令及源码备份。移除 `DriveResponse` 内不可达的 `SIM_ONLY`。场地、车辆是否静止、走廊、定位和传感器可变，仍在动作前和实际运行需要的时刻判断。区分启动未就绪与运行故障。让命令在一次退出中只停一次。寻路和辨识共用各自的 `onExit`。固定路线由 `finish` 在结束时停车，外部取消走 `onCancel`，保留 #29 的停车后通知顺序。
- 三桩预热在读取编辑点前只查一次完整训练图，八门、三桩数与方向表按实际消费者核验。菜单发布早于地图装配，保留按启动选项裁剪。地图身份、参数格式、可通行性、候选和连续扫掠分别来自不同证据。拒绝过期起点时利用当场判断决定是否刷新，保留一次上限。
- 车型选择与分轴资格集中在配置边界。装配按已确认模式写入一次选定增益和耦合。保留每个模块自己的参数副本、设备上限及独立读回。区分选项解析、设备运行状态与回放原始输入。对相同批次的反馈形状和时间窗口复用已有判据。
- 全量检查驾驶仲裁、试验、自动、场地、模拟装配、部署选择、脚本及测试。保留外部输入、随时间变化的状态、不同 JVM 的预检、独立验收和真实退出风险的检查。沿用现有类型，不引入新的配置层、缓存或验收框架。
