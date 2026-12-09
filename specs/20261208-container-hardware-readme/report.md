# 验收报告

- 分支: refactor/container-hardware-readme
- 基线: 3a6aca5
- 日期: 2026-12-08（r1）/ 2026-12-09（r2 收敛 / 终轮文档收尾 / r3 联盟职责修正）
- spec: specs/20261208-container-hardware-readme/（Full，r3，status=complete，用户「改好吧」授权上轮明确方案后直接实施；「好，整理下工作区，然后提交并合入 main」批准本地提交合入）
- 执笔分工：Java 实现、Full spec 五件套、README 由 GLM 5.2 执笔；协调者负责需求整理、复核、SIM/REPLAY 启动与 SDK 取证。

## 1. 改动清单

### 1.1 删除 commissioning 门槛 + B 同型基线

- `DriveConfig`：删 `commissioned` 字段；`combatB()` 由 Falcon500/54/6.0 改为 KrakenX60/46.2/10.11099365/5.12 与 A 同型；calibrationVersion 改 `combat-b-same-type-baseline`。
- `LightsConfig`/`ElevatorConfig`：删 `commissioned` 字段及工厂实参。
- `DriveAssembly`/`LightsAssembly`：删 `realIO` 二次 switch 转发，合并为 `ioFor` 的四分支（SIM/REPLAY/COMBAT_A/COMBAT_B）；Drive 保留有实际解析职责的 `simIO`。
- `Robot.recordMetadata`：删 `HardwareConfigured` 元数据。
- `RobotContainer`：删 `hardwareAlert`（Alert 字段、构造 set、close）。
- `Constants`：`isRealCombat` 已无调用，删除（r1 误保留，r2 删除）；注释去 commissioning。
- `generation/ctre/swerve-b.json`：替换为 `swerve.json` 同型结构，仅 `team_number=12429`（逐车 encoder offset 入口字段保留）。
- 用 `scripts/generate_swerve.py` 重生成 A/B（corvus 26.70.0 下载成功）。B 的官方 raw 与 A 逐字节相同（同输入结构、team_number 不进 Java 常量）。
- `TunerConstants6766.java`：从 `git show HEAD` 恢复 A 人工标定（steer kP100/kD0.5/kS0.1/kV2.501277226446281；drive kP0.15965973333333333/kS0.2568625/kV0.12205576154074074/kA0.008675472213333334；kSpeedAt12Volts5.12；kSlipCurrent60；steer stator60）及中文注释。
- `TunerConstants12429.java`：应用 A 同型基线标定值（非 B 实测，report/spec 已注明）。
- `*.java.raw`：A/B 均为重生成后的官方原始输出（B 与 A 相同），归档于 generation/ctre/。

### 1.2 RobotContainer 瘦身为纯组合根

- `Lights.installPersistent(alliance, localizationHealthy, localizationPrecise)`：常驻联盟色/故障/警告语义效果内聚到 Lights；联盟与健康经供应者注入，Lights 不持 Drive/容器引用；持久任务自持 `persistentHandles` 列表、在 `render()` 内续租（租期 0.1s）。
- `Lights` 辅助灯效任务接口：`headingAssistTask(source)`（持续 AIM 追逐）、`alignAssistTask(source, atGoal)`（到位 READY、未到位 AIM）；AIM/READY 效果组装内聚在 Lights，`allianceColorEffect` 内联三目改为显式分支。
- `controls/ControlBindings`（新）：搬运默认驾驶、电梯请求、锁轮、朝向辅助、对位、方向重置；辅助灯效经 `lights.headingAssistTask`/`lights.alignAssistTask(..., command::atGoal)` 表达，删 `alignmentEffect` 与直接组装 AIM/READY；容器调一次 `install`，`buttons` 由容器持有、传入 `install`、`close` 清理。
- `opmode/auto/AutoFactory`（新）：持 `Drive`+联盟供应者+时钟；`command(name)`/`preview(name)`；ROUTES 与轨迹预热移入。不保留 `routes()` 公开 API。OpMode 改用 `container.autoFactory()`，容器不留 `autoCommand` 薄转发。
- `RobotContainer`：删 `configurePersistentLights`/`alliance*Effect`/`configureBindings`/`alignmentCommand`/`alignmentEffect`/`ROUTES`/`Route`/`autoCommand`/`previewTrajectory`/`alliance()`/`trajectories`/`persistentLights`/`hardwareAlert`/`elevatorConfig` 字段；保留装配、`beforeScheduler`/`afterScheduler`/`modeChanged`/`close`、引用访问器、`autoFactory()`、`now()`。`afterScheduler` 只调 `lights.render()`+`visualizer.update()`。
- 联盟统一输入：`DriverIOGamepad` 构造接 `Mode`，用装配模式判 SIM（不读 Constants.MODE，桌面显式装配 COMBAT_A/B 不误走 SIM 默认）。disabled 时 REAL 已知填 redAlliance/allianceKnown=true、**已知→未知显式清 allianceKnown=false**；SIM 无 FMS 按 `frc.sim.alliance`（默认 blue）填；REPLAY 空 IO 不查环境。`DriverControls.alliance()` 返回 `Optional<Boolean>` 快照。自动工厂、常驻灯效、对位均用这一份记录输入。

### 1.3 README 重写

- 参考 254-2025 README（HEAD `ae1aa582`，先介绍 Team254/Undertow/Java/WPILib，再 Setup Instructions，再 Code Highlights，再 Package Functions）的读者顺序，按本项目内容写中文，不复制其赛季能力/Java17/2025 仿真命令。采用其「先说清是什么、再给可复制命令、再给代码概览」的顺序，不照搬其分节标题。
- 收敛为四节：介绍段 → 快速启动 → 核心功能 → 代码导航 → 后续入口。介绍段明确「6766 队 FRC2027 起始工程，Java25/WPILib/Commands v2；底盘控制、自动、定位，实车/SIM/REPLAY 共用控制层」，不一上来列 HALSIM/系统时钟/轮力求解实现细节。
- 快速启动：准备一句（JDK25+WPILib，首次按 [工作区搭建]），删原 README 解释 `JAVA_HOME`/`PATH`/`java` 如何找可执行文件的长括号；构建单列（`./gradlew build`，Windows 注 `.\gradlew.bat`）；各平台仿真命令收进一个 `<details>` 可展开区块（macOS `.dylib`/Linux `.so`/Windows `.dll` 三条已验证命令）。裸 `./gradlew run` 只启动 SIM、不经 DS 交互，需 DS 时第一遍就带扩展启动——明确写出，不给「裸 run 后直接 DS 使能」的错误流程。DS 连 `127.0.0.1` 选 straight/arc 使能、AdvantageScope 连 `localhost` 看 `/AdvantageKit/RealOutputs/Auto/Result=SUCCESS`、跑自动不需要手柄；Ctrl+C 与改代码重启简明保留；验收判据/配置步骤留链接到指南，不在 README 展开。
- 核心功能：4 条当前代码已有能力——swerve 遥控与驾驶辅助、Choreo 轨迹+PathPlanner 解算、AprilTag 多相机定位、AdvantageKit 日志与回放（SIM 可视化/CANdle 归并到此条）；电梯仅 SIM 演示，不写成实车功能。
- 代码导航：6 项（Robot/RobotContainer、controls、commands/drive、subsystems、localization、opmode/auto+pathplanning），每项一句职责、实际路径带链接；末尾后续入口 3 条（AGENTS、ARCHITECTURE、development）。
- 检查：13 个本地链接全部命中；`<details>`/`</details>` 各 1 闭合；`git diff --check` 无空白错误；未跑 Java 测试或持续进程。

### 1.4 文档与测试同步

- AGENTS、ARCHITECTURE（第一段/所有权说明 ControlBindings/AutoFactory/Lights 职责，输出租期由 `Lights.render` 内更新）、calibration、ctre-integration、ctre-motor-best-practices（删旧 worktree占位说明）、module-template、verification-scenarios（删错误参数个数）、localization-walkthrough、frc-run skill、subsystems/drive/vision AGENTS、lights/AGENTS（写清 LightsIOCombatA/B 入口）：commissioning/RobotContainer 内聚/alliance 措辞同步；历史 specs 不追改。
- IOCombatA/B（drive、lights）注释更新，无 commissioning 残留。
- `RobotIdentityTest` 防御性注释缩为测试职责。
- `ElevatorAssembly`、`field/FieldTransforms`、`FollowTrajectoryTest` 经核对无改动（不写成已改）；新增 `DriverIOGamepadTest`（REAL 已知→未知清空、SIM 默认联盟）。

### 1.5 r3 联盟职责修正（用户「改好吧」授权）

用户纠正：`DriverIOGamepad` 写联盟逻辑奇怪，sim 应能读到联盟，整个项目应有通用读联盟接口（适合放入 `RobotContainer.java`）。r2 把联盟记录在 `DriverIO` 快照并按 `frc.sim.alliance` 兜底，r3 改为框架原生入口：
- `RobotContainer.alliance()`：新增 `public Optional<Alliance> alliance() { return MatchState.getAlliance(); }`，与系统时钟同类框架全局状态；顶层注释说明允许容器暴露框架全局状态，灯效等策略仍内聚模块。
- `DriverIO`：删 `redAlliance`/`allianceKnown` 字段。`DriverIOGamepad` 删全部联盟/disabled 冻结逻辑、`Mode` 字段与构造实参、`MatchState`/`RobotState`/`Alliance` 导入，只 `DriverIOGamepad(int port)` 读手柄轴/按钮/连接。
- `DriverControls`：构造注入 `Supplier<Optional<Alliance>>`，`allianceForward()` 用之（红 PI、未知零角数学基准不报为蓝）；删 `allianceKnown()`/`redAlliance()`/`alliance()` 及复制记录逻辑。
- `ControlsAssembly.create(Mode, Supplier<Optional<Alliance>>)` 透传；容器传 `this::alliance`，旧构造不留兼容重载。`AutoFactory`/`FollowTrajectory`/`Lights.installPersistent` 全改 `Supplier<Optional<Alliance>>`，只在几何/颜色映射判 `Alliance.RED`；未知仍 UNKNOWN_ALLIANCE/白，不 `orElse(BLUE)` 伪造已知。
- `ControlBindings.install` 接联盟供应者；`alignmentCommand` 用 `Commands.defer` 在命令开始时读已知联盟冻结目标，未知只 `drive.run(drive::stop)`，避免运行时空 Optional 抛异常或兼容层。
- 删 `frc.sim.alliance` 兜底与 `build.gradle` 该系统属性透传。AdvantageKit 负责 DS 联盟日志与回放，不在 DriverIO 复制。
- 文档同步：AGENTS 硬约束联盟条、ARCHITECTURE 职责归属+联盟入口、logging.md（Driver 只记手柄，联盟在框架 DriverStation/AllianceStation）、verification-scenarios、frc-run skill、coordinates-config。
- 测试：`DriverIOGamepadTest` 改为手柄轴/按钮/连接读取测试（`DriverStationSim` 驱动 HID，轴可用位掩码 0b1111）；`RobotContainerTest` 删 `driver.red` 复制字段、用官方 DS 设联盟测红方视角、新增 `nativeAllianceReflectsDriverStationUnknownRedBlueUnknown`、前后恢复 DS 联盟；`FollowTrajectoryTest` 联盟改 `Optional.of(Alliance.BLUE)`；`LightsTest` `Optional<Boolean>`→`Optional<Alliance>` 并补蓝用例。

## 2. 验证

### 2.1 普通测试

r3 收尾独立解析 `build/test-results/test/TEST-*.xml`：19 套件 **89 测试，failures=0 errors=0 skipped=0**。日志 `/tmp/frc-container-hardware-readme-alliance-r3-final-build.log`（`JAVA_HOME=/Users/yuhao1118/wpilib/2027_alpha5/jdk ./gradlew spotlessApply build`，BUILD SUCCESSFUL in 19s）。`git diff --check` 干净；全仓无 `frc.sim.alliance`/`controls::alliance`/DriverIO 联盟字段残留。r2 基线 85 测试，r3 删 2 旧联盟用例、加手柄读取 3 用例 + 容器原生联盟 1 用例 = 87；收尾再补 2 条用例（未知联盟按住对位持续停车/释放恢复默认驾驶、FollowTrajectory 未知拒绝启动且红方按官方 mirrorY 重置起点）= 89。

（注：上轮 r3 首个全量 build 中 `VisionSimTest.fieldMapShowsModelPoseAndCameraMounts` 出现一次失败，随后独立套件与最终全量 PASS。此前报告「属既有计时偶发、非本任务所致」缺乏根因证据，现如实记录：该用例一次失败、重跑通过、原因未定位；未为此修改视觉/依赖或跑额外诊断。本次收尾全量 build 一次通过，未复现。）

| 测试套件 | 用例数 | 结果 |
| --- | --- | --- |
| RobotContainerTest（默认驾驶/锁轮优先级/朝向重置/红方视角(DS 设红)/自动占底盘/禁用停车/容器原生联盟 unknown→红→蓝→unknown/未知联盟按住对位持续停车释放恢复） | 9 | PASS |
| DriverIOGamepadTest（r3 改写：轴取反/按钮/dpad/disconnected） | 3 | PASS |
| LightsTest（分区/租期/释放/动画清理/断连恢复/WithLights/常驻续租与联盟色白红蓝健康优先级） | 5 | PASS |
| FollowTrajectoryTest（straight SUCCESS；未知联盟拒绝启动且红方按官方 mirrorY 重置起点） | 2 | PASS |
| DriveAssistTest（settle/timeout/held/manualOverride/heading） | 4 | PASS |
| TunerConstants6766GainsTest（A 标定值恢复、A/B Pro=true） | 6 | PASS |
| FrameObservationSolverTest | 22 | PASS |
| VisionTest / GatedTrajectoryFollowerTest / ElevatorStateMachineTest | 5 / 5 / 5 | PASS |
| 其余定位/视觉/电梯/可视化/场地/生成套件 | 23 | PASS |

生成资产核对（`git diff HEAD`）：`TunerConstants6766.java` 无差异；Choreo 轨迹无 diff；`swerve.json`/`swerve-b.json` 除 `team_number`（6766/12429）外字典相等；A/B `.raw` 逐字节相同；A/B `.java` 仅类名不同。

### 2.2 SIM/REPLAY 取证（r2 历史 / r3 协调者已实跑）

**r2 已取证（联盟仍在 DriverIO 快照时的结果，仅历史参考，不沿用作 r3 验收）**：

**SIM**：`JAVA_HOME=/Users/yuhao1118/wpilib/2027_alpha5/jdk HALSIM_EXTENSIONS="$PWD/build/jni/release/libhalsim_ds_socket.dylib" ./gradlew run -Dfrc.sim.pose=2,2,0`。stdout 确认 `DriverStationSocket Initialized`、`Successfully loaded extension`、`Robot program startup complete`；NT 5810 发布成功。日志 `logs/akit_26-12-09_00-37-34.wpilog`：元数据 SIM，`/Driver/AllianceKnown=true`、`/Driver/RedAlliance=false`（**r3 后这两个键不再存在**，联盟改由框架 `/DriverStation/AllianceStation` 记录），`/RealOutputs/Drive/Request=Idle`，`/RealOutputs/Simulation/GroundTruth=[2,2,0]`，`/RealOutputs/Localization/FusedPose` 172 个变化样本末值 `[1.9992451428822815, 2.000368856747168, 2.132791751430157e-05]`；Lights onboard 由 `health-warning`(BLINK 黄) 转 `base-alliance`(SOLID 蓝)。

**REPLAY**：`AKIT_LOG_PATH="$PWD/logs/akit_26-12-08_14-24-58.wpilog" JAVA_HOME=... ./gradlew run`，exit 0 `BUILD SUCCESSFUL in 9s`，产物 `logs/akit_26-12-08_14-24-58_replayed.wpilog`。SDK 比对：14 个 `/Driver` 字段时间戳与值完整相同（r3 后 `/Driver` 少 `RedAlliance`/`AllianceKnown` 两键，此比对不能直接沿用）；源 `FusedPose` 3834 / 回放 3833，共同 3833 时间戳全一致、`max_component_error=0`；基础灯效 5 个渲染变化校验 0 失败。

**r3 协调者已实跑（联盟改原生 `MatchState` 入口后的实际结果）**：

**SIM**：stdout `/tmp/frc-container-hardware-readme-alliance-r3-sim-run.log` 确认官方 ds_socket `Successfully loaded`、`Robot program startup complete`；真实日志 `logs/akit_26-12-09_11-58-45.wpilog`。NT `/tmp/frc-container-hardware-readme-alliance-r3-sim-nt.json`：原生 `AllianceStation=0` UNKNOWN，所有字段 `exists=true` 且 `time_ns` 非 0；`ForwardDirection=0`；Lights 来源 `base-alliance` 且 SOLID 白，常驻三来源都在；`Drive/Request=Idle`；`GroundTruth=[2,2,0]`；`FusedPose` 持续更新。SIM SDK `/tmp/frc-container-hardware-readme-alliance-r3-sim-check.json`：`/Driver` 12 个手柄字段，旧 `AllianceKnown`/`RedAlliance` 均不存在；NativeDS 状态 unknown，两个基础灯效变化均白色 `matches=true`；驾驶前方 0rad 误差 0。不把未知兜底为蓝，不称 DS 交互四场景通过。stdout 初始化有 loop watchdog 提示、终止后 CAN stale 提示，未为此修改模型/依赖；本次仅验收启动与联盟，不宣称 100Hz 时序全部通过。SIM 进程已由 StopCommand 停止、确认 5810 空闲后才跑 REPLAY。

**REPLAY**：`AKIT_LOG_PATH` 指向本 worktree `logs/akit_26-12-08_14-24-58.wpilog`，stdout `/tmp/frc-container-hardware-readme-alliance-r3-replay-run.log`：exit 0 `BUILD SUCCESSFUL in 10s`，产物 `logs/akit_26-12-08_14-24-58_replayed.wpilog`。REPLAY SDK `/tmp/frc-container-hardware-readme-alliance-r3-replay-check.json`：
- 原生 DS records 与源逐字相同：`(2775533747634000,0)`、`(2775586211474000,1 RED_1)`、`(2775595811455000,4 BLUE_1)`。
- 12 个实际手柄输入字段时间戳与值全部相同。
- `ForwardDirection` 3 变化 `0rad→PI→0rad`，按原生 DS 未知/红/蓝逐项误差 0。
- 基础灯效 5 个变化按原生 DS 未知白/红红/蓝蓝全部 `matches=true`。
- 源 `FusedPose` 3834、r3 回放 3833、共同 3833 全同、`max_component_error=0`；与已保留 r2 回放 `/tmp/frc-container-hardware-readme-r2-replayed.wpilog` 的 3833 样本全部一致。

> 关于回放日志 Driver 表列数的澄清：回放日志 Driver 表仍保留源日志已有的旧 `AllianceKnown`/`RedAlliance` 列——这是 AdvantageKit 保留源表的原生行为；生产 `DriverIO` 已移除且没有读取这些字段，**不能声称旧源日志回放表也必然只剩 12 列**。只有新 SIM 录制的 Driver 表为 12 列。不新增兼容代码。

### 2.3 交互四场景：受工具阻塞，未验收

Computer Use `get_app_state(bundle org.wpilib.firstdriverstation)` 多次报 `MAC_LOCKED_USE_NOT_READY: turn_not_registered`，`check_permissions` 显示 accessibility/screenRecording 已 granted。DS 扩展实际已连上（SIM stdout 已确认），障碍是工具不能检查/操作 DS UI，不称 DS 没启动/无扩展。straight/arc 使能、DS 红方镜像、运行中禁用停车、取消重运行、AdvantageScope 截图未完成；普通测试有对应覆盖，仍不能称 SIM 四场景已过，待桌面工具恢复后由协调者继续验收。

## 3. README 读者视角复查

参考 254-2025 README（HEAD `ae1aa582`）的读者顺序，针对「首次了解项目的开发者扫读快速明白是什么、如何启动」这一短 README 目的做两轮复查。采用 254 的「先介绍是什么 → 再 Setup 给可复制命令 → 再 Code Highlights/Package Functions」顺序，按本项目内容写中文，不复制其赛季能力/Java17/2025 仿真命令。取舍以读者主线为准，不为通用规则堆步骤表/插图/流程审批。

- 第一轮（对照 254 结构与扫读目的）：原 README 只有三节、缺功能与代码概览 → 改为四节结构（介绍→快速启动→核心功能→代码导航→后续入口），让读者第一屏辨认项目与启动入口、后续理解「提供什么、去哪里看」；准备段堆 `JAVA_HOME`/`PATH`/`java` 查找长括号、详述已在指南 → 删长括号、准备收一句并链接工作区搭建；三平台命令各占独立代码块、构建重复 → 构建单列、各平台仿真命令收进一个 `<details>` 可展开区块，扫读与复制执行都方便；裸 `run` 后直接 DS 使能的流程是错的 → 明确「需 DS 时第一遍就带扩展启动」，裸 `run` 只启动 SIM。新增核心功能（4 条当前代码能力，电梯 SIM 演示不写成实车）与代码导航（6 项带链接）两节。
- 第二轮（作为初次开发者核对）：能找到启动命令（构建单列 + 可展开三平台命令）、能辨认项目是什么（介绍段）、能找到功能（核心功能 4 条）与目录（代码导航 6 项带链接）→ 接受。确认 13 个本地链接全部命中、`<details>`/`</details>` 闭合、`git diff --check` 无空白错误；不把 README 扩成详细操作手册，验收判据/配置步骤留链接到指南。

## 4. 未验证项

- 实车 CAN/固件/精度/CANdle 动画恢复：未操作真车，留设备验收。删除 commissioning 门槛后，A/B 实车按队号直接建真实 IO——实车驱动仍需固件/接线核实与用户授权。
- B（12429）实车：B 值为同型基线非实测，实车需独立标定。
- 电梯真实 IO：本就无，仍 SIM 演示；本轮不新增开关。
- 主工作区 `simgui-ds.json`：本任务期间协调者对其原有窗口设置的修改已存入命名 stash，其他任务 worktree 保留；详见 §8。
- 交互四场景：见 §2.3，待桌面工具恢复后由协调者继续验收。

## 5. 剩余工作

- 用户已批准本地提交合入（「好，整理下工作区，然后提交并合入 main」），由协调者执行 Git 操作；合入完成以实际推送/合并结果为准，本报告不提前声称合入已完成。
- 交互四场景待桌面工具恢复后由协调者继续验收（§2.3）。

## 6. 变更记录

- r1（2026-12-08）：初版实施，82 测试通过。
- r2（2026-12-09）：第一轮复核收敛修正——DriverIOGamepad 模式注入与联盟清空、Lights 辅助任务接口与内联三目消除、Assembly 合并四分支、删除 isRealCombat/elevatorConfig 字段/routes()、README 三节、文档与 spec 一致化、新增 DriverIOGamepadTest 与 Lights 持续续租测试；85 测试通过。
- 终轮（2026-12-09，不变目标，未提升 revision）：协调者完成 SIM/REPLAY 取证与 SDK 逐项比对；交互四场景受 Computer Use 工具阻塞未验收；spec/plan/tasks/research/test-plan 收敛为当前事实；report 准确署名。状态 implemented，待用户 review。
- README 二次修正（2026-12-09，不变目标，未提升 revision）：参考 254-2025 README（HEAD `ae1aa582`）读者顺序，README 改为四节结构（介绍→快速启动→核心功能→代码导航→后续入口）；准备删 `JAVA_HOME`/`PATH` 长括号、构建单列、各平台仿真命令收进 `<details>` 可展开区块、明确裸 `run` 不经 DS；新增核心功能与代码导航两节；13 链接全命中、折叠区块闭合、`git diff --check` 干净。调研元信息（参考仓库/commit/采用顺序）记于此处，不进 README 正文。
- 本轮复核：功能概览去实现标识，启动步骤分行，Robot/RobotContainer职责分别说明。
- r3（2026-12-09，用户「改好吧」授权）：联盟职责修正——`RobotContainer.alliance()` 返回原生 `MatchState.getAlliance()`，`DriverIO`/`DriverIOGamepad` 删全部联盟字段与 `frc.sim.alliance` 兜底只读手柄，`DriverControls` 注入 `Supplier<Optional<Alliance>>`，`AutoFactory`/`FollowTrajectory`/`Lights`/`ControlBindings` 全改原生枚举供应者，对位用 `Commands.defer` 冻结已知联盟目标，未知不伪造蓝方；AdvantageKit 负责联盟日志与回放。
- r3 收尾（2026-12-09，不变目标，未提升 revision）：补两条必要测试路径——`RobotContainerTest.alignUnknownAllianceHoldsAndStopsReleaseRestoresDriving`（未知联盟按住对位只停车不伪造蓝方目标、释放恢复默认驾驶）与 `FollowTrajectoryTest.unknownAllianceRejectsAndRedMirrorsStartPose`（未知联盟 initialize→UNKNOWN_ALLIANCE 且不重置原位姿、红方按官方 `mirrorY` 重置起点）；`DriverControls.update()` 注释由「保留上一赛季日志表/键」改为「记录本周期手柄快照，回放由 Logger 恢复」。协调者已实跑 SIM/REPLAY 与 SDK 逐项比对（§2.2 r3），交互四场景/实车/B 独立标定未验收。89 测试 0 失败 0 skip，19 套件。

## 7. 注释清理核查（2026-12-09，不变目标，未提升 revision）

注释清理：`RobotContainer.java` 顶部保留 3 行职责说明（去掉「不做具体控制逻辑」「不在输入层复制记录」），`enabled` 注释改为「为电梯提供使能状态」，共享联盟注释改为「为自动、灯效和绑定提供联盟状态」，`now()` 注释改为「提供系统时钟」，`alliance()` 删除长 Javadoc 只留「读取当前联盟。」。Java 逻辑、类型、方法、字段、调用不变。

协调者检查生产源码：直接 DS 联盟查询只有 `RobotContainer.alliance()`（`MatchState.getAlliance()`）一处；`DriverControls` 经 `ControlsAssembly`、`ControlBindings` 对位、`AutoFactory` 到 `FollowTrajectory`、`Lights` 四条消费链都接收 `this::alliance` 原生 `Supplier<Optional<Alliance>>`。测试中对 `MatchState` 的直接引用是测试夹具；`FieldTransforms` 只吃参数。源码无 `frc.sim.alliance`、无旧 `DriverIO` 联盟字段、无 `Optional<Boolean>` 联盟接口。

## 8. 运行证据归档（2026-12-09，不变目标，未提升 revision）

- 协调者已将本任务运行证据复制到主工作区 `/Users/yuhao1118/frc-workspace/frc-2027/logs/container-hardware-readme/`：原始 wpilog 日志在 `wpilogs/`，本轮（r3）指标快照与 JUnit 结果在 `r3/`。
- 主工作区原有的 `simgui-ds.json` 窗口设置改动已存入命名 stash；其他任务 worktree 保留。
