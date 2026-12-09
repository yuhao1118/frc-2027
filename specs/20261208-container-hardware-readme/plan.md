# 实施方案

基线 3a6aca5，分支 refactor/container-hardware-readme。按依赖顺序分阶段实施，每阶段落盘后给一句进展。

## 阶段 A：删除 commissioning 门槛 + B 同型基线 + 生成

### A1. Config 字段清理

- `DriveConfig`：删 record 字段 `boolean commissioned`；`combatA()` 去掉 `true` 实参；`combatB()` 去掉 `false` 实参，并把 motor 改 `KrakenX60`、mass 46.2、inertia 10.11099365、maxModuleVelocity 5.12（与 A 同型）；其余从 `TunerConstants12429` 读取（重生成后与 A 同结构）。更新类顶中文注释（去「标定状态」「Pro 授权默认开启」措辞按现状保留 Pro=true）。
- `LightsConfig`：删 `boolean commissioned`；`combatA/B` 去实参（`create` 不再接收 commissioned）。
- `ElevatorConfig`：删 `boolean commissioned`；`combatA/B`/`create` 去实参。注释保持「SIM 演示、非实测」。

### A2. Assembly 消费者清理

- `DriveAssembly`：删 `realIO` 二次 switch 转发，合并为 `ioFor` 的四分支（SIM/REPLAY/COMBAT_A/COMBAT_B）；保留有实际解析职责的 `simIO`。
- `LightsAssembly`：同上合并为四分支 `ioFor`。
- `ElevatorAssembly`：经核对无改动（本就实车空 IO，无 commissioned 消费）。

### A3. Robot / RobotContainer / Constants

- `Robot.recordMetadata`：删 `HardwareConfigured` 元数据行。
- `RobotContainer`：删 `hardwareAlert` 字段、构造时 `set(...)`、`close()` 中 `hardwareAlert.close()`；`elevatorConfig` 字段仅构造时用，改为局部变量不存字段。
- `Constants`：`isRealCombat` 已无调用，删除；注释去 commissioning 措辞。

### A4. 生成与标定恢复

- `generation/ctre/swerve-b.json`：整体替换为 `swerve.json` 内容，仅 `team_number` 改 12429（保留逐车 encoder offset 入口字段，值同 A 基线——无 B 实测）。
- 跑 `python3 scripts/generate_swerve.py`（下载 corvus，重生成 A/B `.raw` 与 `.java`）。
- **恢复 A 标定**：`TunerConstants6766.java` 的 `steerGains`/`driveGains`/`kSpeedAt12Volts`/`kSlipCurrent`/steer stator limit 与中文注释按 `git show HEAD` 原文件恢复。其余结构（几何/传动/ID/offset/反转/Pigeon/canFd/Pro/sim 惯量摩擦）保留重生成结果（应与 HEAD 一致）。
- **B 同型基线**：`TunerConstants12429.java` 应用 A 的同型标定值（同型号基线），report 注明非 B 实测。
- 核对：`diff <(git show HEAD:src/main/java/frc/robot/generated/TunerConstants6766.java) TunerConstants6766.java` 应只发生在预期处（无差异或仅注释），确保 A 物理/轨迹不变。

## 阶段 B：RobotContainer 瘦身 + 联盟统一输入

### B1. Lights 内聚常驻效果

- `Lights` 新增 `installPersistent(Supplier<Optional<Alliance>> alliance, BooleanSupplier localizationHealthy, BooleanSupplier localizationPrecise)`：内部提交 base-alliance（STATIC）、health-fault（STATE）、health-warning（STATE）三个持久任务，自持 `persistentHandles` 列表（不返回句柄给容器）。效果组装在 Lights 内（联盟色→红/蓝/白；不健康→FAULT 闪；健康不精确→WARNING 闪）。
- `Lights` 常驻任务续租：持久任务在 `render()` 内部 `renew()`（租期仍 0.1s）；容器 `afterScheduler` 只调 `lights.render()`，不暴露 `renewPersistent()`。
- `Lights` 加 `LightColor`/`LightEffect` 静态 helper（联盟色映射）内聚，或直接在 installPersistent 内联。
- 容器：删 `persistentLights`/`configurePersistentLights`/`allianceEffect`/`allianceColor`/`faultEffect`/`warningEffect`；装配后调 `lights.installPersistent(allianceSupplier, drive.localization()::healthy, drive.localization()::precise)`。

### B2. controls 绑定入口

- `controls/` 新增 `ControlBindings`：`static void install(EventLoop buttons, DriverControls controls, Drive drive, Lights lights, Field field, Elevator elevator, ElevatorConfig elevatorConfig, DoubleSupplier clock)`。搬运 `configureBindings` 全部内容（默认驾驶、电梯默认、dpad、xLock、holdHeading、alignPose、resetForward）。辅助灯效经 Lights 任务接口表达：`lights.headingAssistTask`/`lights.alignAssistTask(source, command::atGoal)`，不在绑定层组装 AIM/READY 效果。
- 容器：删 `configureBindings`（`buttons` 由容器持有，传入 `ControlBindings.install`，`close` 清理）。容器构造调 `ControlBindings.install(...)`。
- `controls/ControlsAssembly`：`create(Mode, Supplier<Optional<Alliance>>)` 透传联盟供应者给 `DriverControls`；`DriverIOGamepad(port)` 不再接 `Mode`。

### B3. opmode/auto 自动工厂

- `opmode/auto/` 新增 `AutoFactory`：持 `TrajectoryRepository`+`Drive`+`Supplier<Optional<Alliance>> alliance`+`DoubleSupplier clock`；构造时 `preload(ROUTES)`；`Command command(String name)`（Hold→lockWheels，其余→FollowTrajectory，未知→stop）；`void preview(String name)`（记录 Auto/Trajectory、Auto/Name）。`ROUTES` 常量搬入此类，不保留 `routes()` 公开 API。容器提供 `autoFactory()` 引用，不留 `autoCommand` 薄转发。
- OpMode（`HoldAuto`/`StraightOpMode`/`ArcOpMode`）：改用 `robot.container().autoFactory()` 调 `command`/`preview`。
- 容器：删 `ROUTES`/`autoCommand`/`previewTrajectory`/`trajectories`；提供 `autoFactory()` 引用。`TrajectoryRepository` 预热移到 AutoFactory 构造。

### B4. 联盟统一入口（r3）

- `RobotContainer` 新增 `public Optional<Alliance> alliance() { return MatchState.getAlliance(); }`：与系统时钟同类框架全局状态，允许容器暴露；灯效等策略仍内聚模块。
- `DriverIO`：删 `redAlliance`/`allianceKnown` 字段。`DriverIOGamepad` 删全部联盟/disabled 冻结逻辑、`Mode` 字段与构造实参、`MatchState`/`RobotState`/`Alliance` 导入，只 `DriverIOGamepad(int port)` 读手柄轴/按钮/连接。
- `DriverControls`：构造注入 `Supplier<Optional<Alliance>> alliance`，`allianceForward()` 用之（红方 PI、未知零角数学基准不报为蓝）；删 `allianceKnown()`/`redAlliance()`/`alliance()` 及复制记录逻辑。
- `ControlsAssembly.create(Mode, Supplier<Optional<Alliance>>)` 透传联盟供应者；容器传 `this::alliance`。旧构造不保留兼容重载。
- `AutoFactory`/`FollowTrajectory`/`Lights.installPersistent` 全改 `Supplier<Optional<Alliance>>`；只在几何/颜色映射判 `Alliance.RED`。`FieldTransforms` 既有 `boolean` 几何参数保留不变。自动联盟未知仍 `UNKNOWN_ALLIANCE`，灯效未知仍白，不 `orElse(BLUE)` 伪造已知。
- `ControlBindings.install` 接同一联盟供应者；`alignmentCommand` 改用 `Commands.defer` 在命令开始时读已知联盟冻结目标，未知只 `drive.run(drive::stop)` 不伪造蓝方目标，避免运行时空 Optional 抛异常或兼容层。
- REAL/SIM/REPLAY 同用原生接口；AdvantageKit 负责 DS 联盟日志与回放，不在 DriverIO 复制。删 `frc.sim.alliance` 兜底与 `build.gradle` 该系统属性透传。

## 阶段 C：README 重写

- 参考 254-2025 README（HEAD `ae1aa582`）的读者顺序（介绍→Setup→Code Highlights→Package Functions），按本项目内容写中文，不复制其赛季能力/Java17/2025 仿真命令。
- 一级节控制在四节左右：
  - 介绍段：6766 队 FRC2027 起始工程，Java25/WPILib/Commands v2；底盘控制、自动、定位，实车/SIM/REPLAY 共用控制层。不一上来列 HALSIM/系统时钟/轮力求解实现细节。
  - 快速启动：准备一句（JDK25+WPILib，首次按工作区搭建），删 `JAVA_HOME`/`PATH`/`java` 查找长括号；构建单列（`./gradlew build`，Windows 注 `.\gradlew.bat`）；各平台仿真命令放一个 `<details>` 可展开区块（macOS/Linux/Windows 已验证命令）；裸 `run` 只启动 SIM 不经 DS、需 DS 时第一遍就带扩展启动；DS 连 127.0.0.1 选 straight/arc 使能、AdvantageScope 连 localhost 看 `Auto/Result=SUCCESS`、跑自动不需要手柄；Ctrl+C 与改代码重启简明保留；验收判据/配置步骤留链接到指南。
  - 核心功能：3–4 条当前代码已有能力（swerve 遥控/驾驶辅助、Choreo+PathPlanner 解算、AprilTag 多相机定位、AdvantageKit 日志与回放含 SIM 可视化/CANdle 归并）；不把电梯 SIM 演示写成实车功能。
  - 代码导航：5–7 项（Robot/RobotContainer、controls、commands/drive、subsystems、localization、opmode/auto+pathplanning），每项一句职责、实际路径带链接；末尾少量后续入口（AGENTS、ARCHITECTURE、development）。
- 不堆增益/生成详情/视觉日志字段/迁移报告/完整规则；不为压缩改命令。

## 阶段 D：测试与文档同步

- 测试：`RobotIdentityTest`（去 commissioned 断言，B 改 KrakenX60 同型）、`RobotContainerTest`（autoCommand 改 autoFactory、联盟来源）、`LightsTest`（installPersistent API 若触及则补）、`FollowTrajectoryTest`（联盟供应者来源无变化，仅核对）。
- 文档：按 research §5 命中点同步 AGENTS/ARCHITECTURE/calibration/ctre-integration/ctre-motor-best-practices(删占位)/module-template/verification-scenarios/localization-walkthrough/frc-run skill/模块 AGENTS。
- 构建：`JAVA_HOME=... ./gradlew spotlessApply build`，日志 `/tmp/frc-container-hardware-readme-final-build.log`。

## 文件清单

| 文件 | 改动 |
| --- | --- |
| `Constants.java` | 删 `isRealCombat`（无调用），注释去 commissioning |
| `Robot.java` | 删 HardwareConfigured 元数据 |
| `RobotContainer.java` | 瘦身：删灯效内聚/绑定/自动工厂/联盟查询/告警/elevatorConfig 字段，留装配+周期协调+引用 |
| `DriveConfig.java` | 删 commissioned；B 改 KrakenX60 同型 |
| `DriveAssembly.java` | 删 commissioned 门，合并为四分支 ioFor |
| `LightsConfig.java` | 删 commissioned |
| `LightsAssembly.java` | 删 commissioned 门，合并为四分支 ioFor |
| `Lights.java` | installPersistent 常驻效果内聚 + 辅助灯效任务接口 + 消除内联三目 |
| `ElevatorConfig.java` | 删 commissioned |
| `controls/DriverControls.java` | 注入联盟供应者，删 allianceKnown/redAlliance/alliance |
| `controls/DriverIO.java` | 删 redAlliance/allianceKnown 字段 |
| `controls/DriverIOGamepad.java` | 删联盟逻辑，只读手柄轴/按钮/连接 |
| `controls/ControlBindings.java`（新） | 绑定入口；对位用 Commands.defer 冻结已知联盟目标 |
| `opmode/auto/AutoFactory.java`（新） | 自动命令工厂+预览+ROUTES |
| `opmode/auto/*.java` | 改用 AutoFactory |
| `field/FieldTransforms.java` | 联盟读取改容器供应者（无源码变化，调用方改） |
| `generation/ctre/swerve-b.json` | A 同型，team_number=12429 |
| `generated/TunerConstants6766.java` | 恢复 A 标定 |
| `generated/TunerConstants12429.java(.raw)` | 重生成 + 同型基线 |
| `README.md` | 重写 |
| docs/skill/AGENTS | 同步措辞 |
| 测试 | 按新结构更新 |
