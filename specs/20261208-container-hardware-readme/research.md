# 调研

## 1. commissioning 门槛的现有足迹

`rg commissioned` 命中 9 个 Java 文件 + 多处 docs。结构如下：

- `DriveConfig`：record 字段 `boolean commissioned`；`combatA()` 传 `true`，`combatB()` 传 `false`。
- `DriveAssembly.realIO`：`if (!config.commissioned()) return new DriveIO(){};` —— 未标定实车不建设备。
- `LightsConfig`：record 字段 `boolean commissioned`；`combatA/B` 都传 `false`（灯效从未 commission）。
- `LightsAssembly.realIO`：同结构，未标定返回空 IO。结果：**灯效真实 IO 在实车模式下当前永远不创建**（A/B 均 false）。
- `ElevatorConfig`：record 字段 `boolean commissioned`；`combatA/B` 都传 `false`；`ElevatorAssembly` 对实车与回放一律空 IO（电梯本就无真实 IO，字段纯闲置）。
- `RobotContainer`：`hardwareAlert`（`Alert` "Hardware not commissioned"），构造时 `hardwareAlert.set(isRealCombat && !driveConfig.commissioned())`，`close()` 关闭。
- `Robot.recordMetadata`：`HardwareConfigured = isRealCombat(mode) && configs.drive.commissioned()`。
- `Constants.isRealCombat`：返回 `mode==COMBAT_A||COMBAT_B`。r2 确认无调用，已删除（r1 误保留）。

**结论**：`commissioned` 是纯人工门槛，不反映硬件差异。删除后 A/B 实车按队号直接建真实 IO；SIM/REPLAY 路径不变。灯效：删除门槛后 A/B 实车建 `LightsIOCombatA/B`（CANdle），与底盘一致；SIM 仍 `LightsIOSim`，REPLAY 空。电梯：字段闲置，直接删，实车仍空 IO（无真实实现）。

## 2. B 同型基线与生成链

- 旧项目参考 `AdvantageKit6766`（HEAD `dbbac622ee3f46ec9aa9adb29ee2e17dcf1708d7`，`src/main/java/frc/robot/generated/TunerConstants.java`）：仅一套常量，无 B 实测，`kSlipCurrent=60`/`kSpeedAt12Volts=5.12`/`Pigeon2` ID 30 可读，故 B 值只能是同型基线。
- `swerve-b.json` 当前是 Falcon500/轮径2.0/传动6.75·12.8/无耦合/Pigeon13/ID1-12 的占位示例；`swerve.json` 是 KrakenX60/轮径1.96/传动6.027·26.09/耦合3.857/Pigeon30/ID见A 的实测结构。
- `generate_swerve.py` 对 (`swerve.json`→`TunerConstants6766`)、(`swerve-b.json`→`TunerConstants12429`) 各跑一次 corvus，输出 `.raw` 与集成后的 `.java`（仅改包名/类名/去 CommandSwerveDrivetrain 工厂）。`team_number` 不出现在生成的 Java 常量里（raw diff 仅硬件结构差异）。
- 故 `swerve-b.json` 改为 `swerve.json` 同型（仅 team_number=12429）后，B 的官方 raw 输出与 A 的官方 raw 输出**逐字节相同**（同一 corvus 版本、同一输入结构）。B 的 `.java` 与 A 的 `.java` 仅类名不同。
- corvus 下载可达（HTTP 200，7.28 MB），脚本可直接跑。
- A 人工标定值（基线 `git show HEAD`）：steer `kP100/kI0/kD0.5/kS0.1/kV2.501277226446281/kA0`；drive `kP0.15965973333333333/kI0/kD0/kS0.2568625/kV0.12205576154074074/kA0.008675472213333334`；`kSpeedAt12Volts=5.12`；`kSlipCurrent=60`；`kSteerStatorLimit=60`；其余结构（几何/传动/ID/offset/反转/Pigeon30/canFd/Pro）以 HEAD 原文件为准。重生成会把这些标定值覆盖回官方默认，必须恢复。
- B 同型基线：B 的 `.java` 复用 A 的同型标定值（同一硬件型号基线），spec/report 注明「同型基线，非 B 实测」。`DriveConfig.combatB()` 改为 KrakenX60/46.2/10.11099365/5.12，几何/传动/offset 从 `TunerConstants12429` 读取（与 A 同结构）。保持 `swerve-b.json` 自身 encoder offset 入口独立（逐车可改）。

## 3. RobotContainer 内聚拆分（参考 254）

254 参考 `254-2025`（HEAD `ae1aa582b1cadb8462e6cb90718880d11a8f42b1`）：`src/main/java/com/team254/frc2025/RobotContainer.java` 311-312 行 `configureBindings` 调 `modalControls.configureBindings()`；`factories/LedFactory.java` 53 行起通过 `container.getLeds()` 调模块 `commandSolidColor` 等 API。本项目落点：

- **常驻灯效效果**（`allianceEffect`/`allianceColor`/`faultEffect`/`warningEffect` + `configurePersistentLights` 续租）：当前在容器，且 `faultEffect`/`warningEffect` 直接读 `drive.localization()`。移入 `Lights`：Lights 持有对 localization 健康与联盟的供应者引用，内聚管理常驻任务与续租。容器不再持 `persistentLights` 列表，`afterScheduler` 只调 `lights.render()`（持久任务由 Lights 在 `render()` 内续租，租期 0.1s）。
  - 设计选择：Lights 新增 `installPersistent(Supplier<Optional<Boolean>> alliance, BooleanSupplier localizationHealthy, BooleanSupplier localizationPrecise)`，内部提交 base-alliance/health-fault/health-warning 三个持久任务、自持句柄列表并在 `render()` 内续租。容器在装配后调一次。Lights 不主动查 Drive——健康/联盟通过供应者注入，Lights 不持容器/Drive 引用。
- **绑定/优先级/辅助组合/对位命令**：归 `controls/` 新增绑定入口（如 `ControlBindings.install(DriverControls, Drive, Lights, Field, Elevator, ElevatorConfig, ...)` 或装配类）。容器调一次。`alignmentEffect`（对位到位灯效）由命令判断 `atGoal`，效果经 `WithLights` 表达——保留 `WithLights` 取消/释放与 Drive 唯一 requirement。
- **ROUTES/autoCommand/previewTrajectory**：归 `opmode/auto`。新增一个轻量自动装配（如 `AutoRoutes`/`AutoFactory` 持 `TrajectoryRepository`+`Drive`+联盟供应者+时钟），提供 `command(name)` 与 `preview(name)`。OpMode 直接用它。容器不再持 `ROUTES`/`autoCommand`/`previewTrajectory`，提供 `autoFactory()` 引用；测试与 OpMode 均经此引用，容器不留 `autoCommand` 薄转发。`TrajectoryRepository` 预热移到工厂构造。
- **联盟统一到输入**：`DriverIOGamepad` 已在 disabled 时记录 `allianceKnown`/`redAlliance`。SIM 默认联盟在 `DriverIOGamepad`/`ControlsAssembly` 输入边界处理（`MatchState` 未知时按 `frc.sim.alliance` 默认填 redAlliance/allianceKnown=true）。REAL 未知仍未知（allianceKnown=false）。REPLAY 不查环境（回放由 Logger 恢复输入）。容器 `alliance()` 方法删除；自动与常驻灯效改用 `controls` 快照供应者（`controls::allianceKnown`/`controls::redAlliance` → `Optional<Boolean>`）。

## 4. 联盟供应者设计

`FollowTrajectory` 接 `Supplier<Optional<Boolean>> alliance`。当前容器 `this::alliance` 直接查 `MatchState`+系统属性。改为：绑定/自动工厂接收一个 `Supplier<Optional<Boolean>>`，实现读 `controls.allianceKnown()/redAlliance()`（输入快照）。这样自动开始时联盟来自本周期已记录输入，符合周期约定。`DriveToPose.alignmentPose` 已用 `controls.redAlliance()`，一致。

SIM 默认联盟：`DriverIOGamepad.updateInputs` 在 disabled 且 `MatchState` 未知时，按 `frc.sim.alliance`（默认 blue）填 redAlliance 与 allianceKnown=true。REPLAY 的 `DriverIO` 是空实现，allianceKnown 默认 false（回放由源日志的输入恢复，不查环境）——这与「REPLAY 不查环境」一致；但回放日志里 `Driver` 输入会被 Logger 恢复，所以回放自动联盟来自恢复的输入，正确。

## 5. 文档命中点

`rg` 命中需同步的 docs：`AGENTS.md`（118/131 行 commissioning 硬约束、66 行 RobotContainer 描述）、`ARCHITECTURE.md`（64 行）、`README.md`（5/67 行，整体重写）、`calibration.md`（3/5/18 行）、`ctre-integration.md`（4/47 行）、`ctre-motor-best-practices.md`（39 行旧 worktree 占位说明，基线 f927585 已过时，本 worktree 基线 3a6aca5 已是 KrakenX60，该占位说明应删除）、`module-template.md`（10 行）、`verification-scenarios.md`（14/26 行 RobotContainer.alliance 描述）、`localization-walkthrough.md`（228/251 行）、`.agents/skills/frc-run/SKILL.md`（28 行 RobotContainer.alliance 描述）、各模块 AGENTS。电机手册旧 worktree 占位说明不应再当当前配置。

## 6. 采用/不采用

- 采用：删除 `commissioned` 全链；B 同型基线；Lights 内聚常驻效果；controls 绑定入口；opmode/auto 自动工厂；联盟统一输入快照。
- 不采用：保留任何 commissioning 兼容开关；为旧业务转发保留 facade；新增自建生成/校验脚本；B 称实测。

## 7. r3 联盟职责修正（用户纠正后的一手核实与方案）

用户纠正：「`DriverIOGamepad` 这里写联盟的逻辑也很奇怪。sim 环境应该是能读到联盟的，退一万步也不应该在这里兜底，整个项目应该有通用的读取联盟的接口（适合放入 `RobotContainer.java`）」。

一手核实（无需重新网上调研）：
- WPILib27 alpha8 `org/wpilib/driverstation/MatchState.java` 36–44：未连 FMS 时读 DS 的队伍联盟设置，`getAlliance()` 返回 `Optional<Alliance>`，调 `DriverStationBackend.getAlliance`；`DriverStationSim.setAllianceStationId` 支持 UNKNOWN/RED_1..3/BLUE_1..3。
- AdvantageKit27 alpha7 `LoggedDriverStation.java`：`saveToLog` 第 26 行记录 `AllianceStation`，`replayFromLog` 第 80–90 行用 `DriverStationSim` 恢复 HAL；`Logger.periodicBeforeUser` 第 305–309 行先恢复 DriverStation 子表；`LoggedOpModeRobot` 循环先 `periodicBeforeUser` 再 `loopFunc`/用户代码。
- 本 worktree 源日志 `logs/akit_26-12-08_14-24-58.wpilog` 的 `/DriverStation/AllianceStation` 原生记录：`(2775533747634000,0 UNKNOWN)`、`(2775586211474000,1 RED_1)`、`(2775595811455000,4 BLUE_1)`。

结论：REAL/SIM/REPLAY 同用原生 `MatchState.getAlliance()`，既不自建 DS 输入/回放 IO，也不用 Driver 联盟日志副本。

r3 方案（用户「改好吧」批准）：
- `RobotContainer.alliance()` 直接返回 `MatchState.getAlliance()` 原生 `Optional<Alliance>`，与系统时钟同类框架全局状态；灯效等策略仍内聚模块经供应者注入。
- `DriverIO`/`DriverIOGamepad` 删全部联盟字段与逻辑、`frc.sim.alliance` 兜底，只读手柄轴/按钮/连接。
- `DriverControls` 注入 `Supplier<Optional<Alliance>>`，驾驶视角用之（红 PI、未知零角基准不报为蓝）。
- `AutoFactory`/`FollowTrajectory`/`Lights.installPersistent`/`ControlBindings` 全改 `Supplier<Optional<Alliance>>`，只在几何/颜色映射判 `Alliance.RED`；未知保持 empty，自动 UNKNOWN_ALLIANCE、灯效白，不 `orElse(BLUE)` 伪造已知。
- 对位命令用 `Commands.defer(Supplier<Command>, Set<Subsystem>)` 在命令开始时读已知联盟冻结目标，未知只 `drive.run(drive::stop)`，避免运行时空 Optional 抛异常或兼容层。
- `FieldTransforms` 既有 `boolean red` 几何参数保留，不为类型改动重构算法。
- 删 `build.gradle` 的 `frc.sim.alliance` 系统属性透传。

不采用：在 DriverIO 任何形式的联盟兜底；`Optional<Boolean>` 联盟接口；为对位未知联盟引入额外策略框架或运行时抛异常。
