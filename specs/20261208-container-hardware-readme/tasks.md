# 任务清单

基线 build 已通过（82 tests），不重复跑。r1 全部完成；r2 收敛修正如下。

## 阶段 A：commissioning 门槛清理 + B 同型基线

- [x] A1 `DriveConfig`：删 `commissioned` 字段；`combatB()` 改 KrakenX60/46.2/10.11099365/5.12 同型；注释更新
- [x] A1 `LightsConfig`：删 `commissioned`；`combatA/B`/`create` 去实参
- [x] A1 `ElevatorConfig`：删 `commissioned`；`combatA/B`/`create` 去实参
- [x] A2 `DriveAssembly`：删 `realIO` 二次 switch，合并为四分支 `ioFor`（SIM/REPLAY/COMBAT_A/COMBAT_B）
- [x] A2 `LightsAssembly`：同上合并为四分支 `ioFor`
- [x] A3 `Robot.recordMetadata`：删 `HardwareConfigured` 行
- [x] A3 `RobotContainer`：删 `hardwareAlert`（字段/set/close）
- [x] A3 `Constants`：删 `isRealCombat`（无调用），注释去 commissioning
- [x] A4 `generation/ctre/swerve-b.json`：替换为 A 同型，team_number=12429
- [x] A4 跑 `python3 scripts/generate_swerve.py` 重生成（corvus 下载成功）
- [x] A4 恢复 `TunerConstants6766.java` A 标定值，核对 `git show HEAD` 一致
- [x] A4 `TunerConstants12429.java` 应用 A 同型基线标定值
- [x] A4 核对 A 物理/轨迹不变（diff HEAD 仅增益/极速/注释，已恢复）

## 阶段 A 修正（r2）

- [x] A3 修正：`Constants.isRealCombat` 无调用，删除（r1 误保留）
- [x] A2 修正：`DriveAssembly`/`LightsAssembly` 删 `realIO` 二次 switch，合并为四分支 `ioFor`

## 阶段 B：RobotContainer 瘦身 + 联盟统一

- [x] B1 `Lights.installPersistent`：常驻联盟色/故障/警告效果内聚 + render 内续租
- [x] B1 `RobotContainer`：删 persistentLights/configurePersistentLights/alliance*Effect，装配后调 installPersistent
- [x] B2 `controls/ControlBindings`（新）：搬运 configureBindings/alignmentCommand/alignmentEffect
- [x] B2 `RobotContainer`：删 configureBindings，调 ControlBindings.install
- [x] B3 `opmode/auto/AutoFactory`（新）：ROUTES + command + preview + TrajectoryRepository 预热
- [x] B3 OpMode 改用 AutoFactory
- [x] B3 `RobotContainer`：删 ROUTES/autoCommand/previewTrajectory/trajectories，提供 autoFactory()
- [x] B4 `DriverIOGamepad`：SIM 默认联盟输入边界处理
- [x] B4 `DriverControls.alliance()`：新增 Optional<Boolean>
- [x] B4 `RobotContainer`：删 alliance()，联盟供应者改 controls::alliance

## 阶段 C：README 重写

- [x] C1 重写 README（是什么→启动→入口），ai-doc-writing skill 复查
- [x] C2 README 二次修正（参考 254-2025 README HEAD `ae1aa582` 读者顺序）：改为四节结构（介绍→快速启动→核心功能→代码导航→后续入口）；准备删 `JAVA_HOME`/`PATH` 长括号、构建单列、各平台仿真命令收进 `<details>` 可展开区块、明确裸 `run` 不经 DS；新增核心功能 4 条与代码导航 6 项；13 链接全命中、折叠区块闭合、`git diff --check` 干净

## 阶段 D：测试与文档

- [x] D1 `RobotIdentityTest`：去 commissioned 断言，B 改 KrakenX60 同型
- [x] D1 `RobotContainerTest`：autoCommand→autoFactory，联盟来源
- [x] D1 `LightsTest`/`FollowTrajectoryTest`/`DriveAssistTest`：核对无回归（5/1/4 用例全 PASS）
- [x] D2 同步 AGENTS/ARCHITECTURE/calibration/ctre-integration/ctre-motor-best-practices(删占位)/module-template/verification-scenarios/localization-walkthrough/frc-run skill/模块 AGENTS；历史 specs 不追改
- [x] D3 `JAVA_HOME=/Users/yuhao1118/wpilib/2027_alpha5/jdk ./gradlew spotlessApply build`：82 测试 0 失败，日志 /tmp/frc-container-hardware-readme-final-build.log
- [x] D4 写 report.md

## 阶段 D 修正（r2）

- [x] D1 `DriverIOGamepad`：构造接 `Mode`，用装配模式判 SIM；REAL 已知→未知显式清 `allianceKnown`。新增 `DriverIOGamepadTest`（REAL 已知→未知清空、SIM 默认联盟）用官方 `DriverStationSim` 验证
- [x] D1 `Lights`：`allianceColorEffect` 消除内联三目；新增 `headingAssistTask`/`alignAssistTask` 任务接口；`ControlBindings` 传 `command::atGoal`，删 `alignmentEffect` 与 AIM/READY 组装
- [x] D1 `RobotContainer`：删 `elevatorConfig` 字段（改局部）；`AutoFactory` 删无调用的 `routes()`
- [x] D1 新增 `LightsTest.persistentAllianceAndHealthPrioritySurviveExpiryAndRender`：常驻续租/联盟色/健康优先级
- [x] D2 `RobotIdentityTest` 防御注释缩为测试职责；`verification-scenarios` 删错误参数个数；`ARCHITECTURE` 第一段/所有权说明 ControlBindings/AutoFactory/Lights 与 render 内续租；lights/AGENTS 写清 IO 入口
- [x] D3 r2 构建：`JAVA_HOME=... ./gradlew spotlessApply build`，**85 测试 0 失败 0 skip**，日志 /tmp/frc-container-hardware-readme-corrected-build.log
- [x] D4 r2 report 更新（实际测试数 85，不硬写错误用例数；SIM/REPLAY 未跑不写通过）

## 阶段 E：协调者最终验收（终轮，不变目标）

- [x] E1 普通测试复核：独立解析 `build/test-results/test/TEST-*.xml`，19 套件 85 测试，failures=0 errors=0 skipped=0（无需再跑）。`corrected-build.log` 记录最后 `spotlessApply test --rerun-tasks`；首次完整 build 成功记录在 `/tmp/frc-container-hardware-readme-glm-corrections.jsonl`，不称 corrected-build.log 仍完整保存首次 build。
- [x] E2 生成资产核对：`TunerConstants6766.java` 对 HEAD 无 diff；Choreo 轨迹无 diff；`swerve.json` 与 `swerve-b.json` 除 `team_number`（6766/12429）外字典相等；A/B 官方 `.raw` 逐字节相同；A/B `.java` 仅类名不同。B 为同型基线，非 B 实测。
- [x] E3 SIM 取证（协调者在本 worktree 启动）：`JAVA_HOME=.../2027_alpha5/jdk HALSIM_EXTENSIONS="$PWD/build/jni/release/libhalsim_ds_socket.dylib" ./gradlew run -Dfrc.sim.pose=2,2,0`。stdout 确认 `DriverStationSocket Initialized`、`Successfully loaded extension`、`Robot program startup complete`；NT 5810 发布成功。日志 `logs/akit_26-12-09_00-37-34.wpilog` 与 `/tmp/frc-container-hardware-readme-sim.json`：元数据 SIM，`/Driver/AllianceKnown=true`、`/Driver/RedAlliance=false`，`/RealOutputs/Drive/Request=Idle`，`GroundTruth=[2,2,0]`，`FusedPose` 172 个变化样本跨 5.318415s、末值 `[1.9992451, 2.0003689, 2.13e-05]`；Lights 常驻三来源都在，onboard 由 `health-warning`(BLINK 黄) 转 `base-alliance`(SOLID 蓝)。SIM 已由 StopCommand 停止、5810 空闲后才跑 REPLAY。
- [x] E4 REPLAY 取证：`AKIT_LOG_PATH="$PWD/logs/akit_26-12-08_14-24-58.wpilog" JAVA_HOME=... ./gradlew run`，exit 0 `BUILD SUCCESSFUL in 9s`，日志 `/tmp/frc-container-hardware-readme-task-replay.log`，产物 `logs/akit_26-12-08_14-24-58_replayed.wpilog`。SDK 比对 `/tmp/frc-container-hardware-readme-replay-comparison.json`：14 个 `/Driver` 字段时间戳与值完整相同；源 `FusedPose` 3834 样本、回放 3833，共同 3833 时间戳全一致、`max_component_error=0`；改动前主工作区同源回放 3833 与任务回放 3833 逐项相同；首个源样本未产新回放值是基线回放同样行为，不称全部 3834 完全匹配。基础灯效 base-alliance 主导的 5 个渲染变化校验 unknown 白/red 红/blue 蓝，0 失败；两联盟输入变化到渲染 19.988ms/39.966ms（25Hz 渲染，不能在输入变化时刻要求效果零延迟）。
- [ ] E5 交互四场景未验收：Computer Use `get_app_state(bundle org.wpilib.firstdriverstation)` 多次报 `MAC_LOCKED_USE_NOT_READY: turn_not_registered`，`check_permissions` 显示 accessibility/screenRecording 已 granted。DS 扩展实际已连上，障碍是工具不能检查/操作 DS UI（不称 DS 没启动/无扩展）。straight/arc 使能、DS 红方镜像、运行中禁用停车、取消重运行、AdvantageScope 截图未完成；普通测试有对应覆盖，仍不能称 SIM 四场景已过。待桌面工具恢复后由协调者继续验收。
- [x] E6 参考代码核实：`AdvantageKit6766` HEAD `dbbac622`，`TunerConstants.java` 仅一套常量，`kSlipCurrent60`/`kSpeedAt12Volts5.12`/Pigeon30 可读；`254-2025` HEAD `ae1aa582`，`RobotContainer.java` 311-312 `configureBindings` 调 `modalControls.configureBindings()`，`LedFactory.java` 53 起经 `container.getLeds()` 调 `commandSolidColor` 等 API。
- [x] E7 README 终轮最小修正 + 两轮读者视角复查（见 report §3）。
- [x] E8 spec/plan/tasks/research/test-plan 收敛为当前事实；report 准确署名。

## 阶段 F：联盟职责修正（r3，用户「改好吧」授权）

- [x] F1 `RobotContainer`：新增 `public Optional<Alliance> alliance() { return MatchState.getAlliance(); }`，顶层注释说明框架全局状态暴露
- [x] F1 `DriverIO`：删 `redAlliance`/`allianceKnown` 字段
- [x] F1 `DriverIOGamepad`：删全部联盟/disabled 逻辑、`Mode` 字段与构造实参、相关导入，只 `DriverIOGamepad(int port)` 读手柄
- [x] F1 `DriverControls`：构造注入 `Supplier<Optional<Alliance>>`，`allianceForward()` 用之；删 `allianceKnown()`/`redAlliance()`/`alliance()` 及复制逻辑
- [x] F1 `ControlsAssembly.create(Mode, Supplier<Optional<Alliance>>)` 透传；容器传 `this::alliance`，旧构造不留兼容重载
- [x] F2 `AutoFactory`/`FollowTrajectory`/`Lights.installPersistent` 全改 `Supplier<Optional<Alliance>>`，只判 `Alliance.RED`；未知仍 UNKNOWN_ALLIANCE/白，不 orElse(BLUE)
- [x] F2 `ControlBindings.install` 接联盟供应者；`alignmentCommand` 用 `Commands.defer` 冻结已知联盟目标，未知只 `drive.run(drive::stop)`
- [x] F2 删 `frc.sim.alliance` 兜底与 `build.gradle` 该系统属性透传
- [x] F3 `DriverIOGamepadTest` 改为手柄轴/按钮/连接读取测试（`DriverStationSim` 驱动 HID，轴可用位掩码 0b1111）
- [x] F3 `RobotContainerTest`：删 `driver.red` 字段、用官方 DS 设联盟测红方视角；新增 `nativeAllianceReflectsDriverStationUnknownRedBlueUnknown`；前后恢复 DS 联盟避免污染
- [x] F3 `FollowTrajectoryTest` 联盟改 `Optional.of(Alliance.BLUE)`；`LightsTest` `Optional<Boolean>`→`Optional<Alliance>` 并补蓝用例
- [x] F4 文档同步：AGENTS（硬约束联盟条）、ARCHITECTURE（职责归属+联盟入口）、logging.md（Driver 只记手柄）、verification-scenarios、frc-run skill、coordinates-config
- [x] F5 `JAVA_HOME=... ./gradlew spotlessApply build`：89 测试 0 失败 0 skip，19 套件，日志 /tmp/frc-container-hardware-readme-alliance-r3-final-build.log；`git diff --check` 干净；无 frc.sim.alliance/controls::alliance/DriverIO 联盟字段残留
- [x] F6 协调者已实跑 SIM/REPLAY 与 SDK 逐项比对（r3 实际结果记于 report §2.2）：SIM 启动/未知联盟不兜底/Driver 12 字段无旧联盟键/灯效白/驾驶前方 0；REPLAY 原生 DS records 与 12 手柄字段逐字相同、ForwardDirection 0→π→0、灯效白红蓝、FusedPose 3833 全同 max_component_error=0、与 r2 回放一致；回放 Driver 表保留源旧列是 AdvantageKit 原生行为，不新增兼容代码。交互四场景仍受 MAC_LOCKED_USE_NOT_READY 阻塞未验收

## 阶段 G：r3 收尾测试与文档回填（不变目标，未提升 revision）

- [x] G1 `RobotContainerTest` 新增 `alignUnknownAllianceHoldsAndStopsReleaseRestoresDriving`：FakeDriver 加 `align` 布尔写 `inputs.alignPose`；UNKNOWN 联盟下 startDriving 后按住 align 数 tick，验证 Drive 资源由非 TeleopDrive 命令持续 scheduled、`requestedVelocity` 停/零；释放按原锁轮节奏 tick 验证默认驾驶恢复。复用原有 fixture 与 DS API，不增框架/不改生产代码
- [x] G2 `FollowTrajectoryTest` 新增 `unknownAllianceRejectsAndRedMirrorsStartPose`：未知联盟 initialize→UNKNOWN_ALLIANCE、isFinished 且不重置原位姿；结束该命令后以 `Optional.of(Alliance.RED)` 初始化另一 FollowTrajectory，`drive.getPose` 等于 `trajectory.mirrorY().getInitialPose(false)` 官方预期。复用 straightLine/FakeDriveIO/Drive，不重复实现几何
- [x] G3 `DriverControls.update()` 注释清理：旧「保留上一赛季日志表/键，让旧录制仍可读」改为「记录本周期手柄快照，回放由 Logger 恢复」
- [x] G4 spec/plan/tasks/test-plan/report 同步 r3 收尾实际结果（89 测试、SIM/REPLAY 实跑证据、VisionSimTest 如实记一次失败重跑通过原因未定位），保持 r1/r2 历史；不新建 spec、不称用户最终验收通过
