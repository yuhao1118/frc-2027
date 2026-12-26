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
| [Grid.Braking](../../src/main/java/frc/robot/field/FieldAssembly.java#L396) | **保留成对参数，改分量名**。`shortGoal`、`shortBounds` 和 `shortBraking` 来自同一份 [practice.properties](../../src/main/navigation/practice-v3/practice.properties)。`3.0 m/s²` 和 `0.10 s` 一起校验、一起生效，数组下标易颠倒，两项哨兵值还要额外表示缺失。沿用仅短程有值，`deceleration → decelerationMetersPerSecondSquared`，保留 `responseSeconds`。Grid 不计算限速或停车距离。 |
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
