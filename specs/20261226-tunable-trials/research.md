# 调研记录

2026-12-26。本次追踪参数从输入到控制器的路径、允许调整的时机，以及判断 AI 试调效果所需的证据。以下证据分为本项目源码、候选变更、框架行为和独立试验。外队代码只读，未构建或运行。

## 1. 6766 从哪里开始

基线为 [yuhao1118/frc-2027 的 7f3ada4](https://github.com/yuhao1118/frc-2027/tree/7f3ada4ed53e1f36606a481071414cb325c3132d)。`src/main` 尚未接入 Tunable。现有[训练记录](../20261221-frc-simulation/report.md#跑到终点就够了吗)中，折返结束后离终点最远 1.86 cm，途中曾相差约 49 cm。三次标准试验的最大偏差为 37.8–52.0 cm。轮胎半径改变 1 mm 后增至 108.2–115.0 cm。只看成功或停车容易漏掉问题，直接加 P 也可能掩盖轮径或定位误差。

| 现有调用 | 对本次设计的影响 |
| --- | --- |
| [Drive](../../src/main/java/frc/robot/subsystems/drive/Drive.java) 的 `TRANSLATION_KP` 和 `HEADING_KP` 均为 5。[TrajectoryConstants](../../src/main/java/frc/robot/pathplanning/TrajectoryConstants.java) 的 `followerTuning`、`pathfindTuning` 共用它们。驾驶辅助和 [RoutePlanner](../../src/main/java/frc/robot/pathplanning/RoutePlanner.java) 也读取同一来源。 | 增益保持 SI 单位 s⁻¹。只在专用固定路线命令里生成本轮副本，避免改一次折返连手动驾驶和动态规划一起变。 |
| [AutoFactory](../../src/main/java/frc/robot/opmode/auto/AutoFactory.java) 的 `loadRoutes` 在装配时缓存轨迹和限制，`segment` 把 `route.limits()` 传给 [FollowTrajectory](../../src/main/java/frc/robot/commands/drive/FollowTrajectory.java)。 | 保留加载器、不可变限制和原有蓝方检查。预览不消耗试次。启动当拍复核后再取冻结值。 |
| [GatedTrajectoryFollower.step](../../src/main/java/frc/robot/pathplanning/GatedTrajectoryFollower.java) 在判门之前计算控制。当前主线的 `FollowTrajectory.step` 之后重新按进度采样。 | 过门时的两次采样可能不同。必须用当拍控制参考评分。`Auto/Clamped` 只能说明参考进度停在门上。 |
| [SimSession](../../src/simtest/java/frc/robot/support/SimSession.java) 按步骤驱动 DS。[RobotBehaviorTest](../../src/simtest/java/frc/robot/RobotBehaviorTest.java) 对照场景的 checks 数量和日志中的实际启动段数。 | 可以在同一 JVM 安排三段、五段。等当前窗口与 run 的反馈，不以非空 `Auto/Result` 推断已经开始。反复启动 Gradle 无法证明热调。 |

逐点读过[标准 Choreo 文件](../../src/main/deploy/choreo)。折返 221 点、11.00 s，车头始终 0°。穿桩 697 点、13.80 s，车头约在 ±45° 间变化。双八字 769 点、17.27 s，车头始终 0°。三者都回起点，适合重复。绕障的终点不同且空间紧，排除。时长是参考轨迹时间，门等待和实际停车另计。

### PR #27 对落点的影响

起草时 [#27](https://github.com/yuhao1118/frc-2027/pull/27) 仍在评审，核对的候选提交为 [55dab4e](https://github.com/yuhao1118/frc-2027/tree/55dab4e6d249cd1b7eee2434615ce337dbef8810)。r2 复核时 head 已更新到 [f378382](https://github.com/yuhao1118/frc-2027/commit/f3783822e2f1a04de2313350caf1d976974d3a19)。该次 CI 已通过，PR 仍开放。两个 head 间，下列菜单、固定跟随及对应整车检查文件未变。实施前以完成评审和 CI 的确切提交为准，检查底盘采样变化对基线的影响。

- [构建](https://github.com/yuhao1118/frc-2027/blob/55dab4e6d249cd1b7eee2434615ce337dbef8810/build.gradle#L13-L37) 统一构建。[CourseOpModes](https://github.com/yuhao1118/frc-2027/blob/55dab4e6d249cd1b7eee2434615ce337dbef8810/src/main/java/frc/robot/opmode/auto/CourseOpModes.java) 把训练入口放入 Utility，历史 Auto 用于旧日志和特定回归。将入口隔离放在 DS 选择和执行检查，放弃额外练习包开关。
- [跟随器](https://github.com/yuhao1118/frc-2027/blob/55dab4e6d249cd1b7eee2434615ce337dbef8810/src/main/java/frc/robot/pathplanning/GatedTrajectoryFollower.java#L225-L263) 返回本拍采样的时相、目标和参考速度。[命令](https://github.com/yuhao1118/frc-2027/blob/55dab4e6d249cd1b7eee2434615ce337dbef8810/src/main/java/frc/robot/commands/drive/FollowTrajectory.java#L231-L239) 已直接记录 `res.target()`。优先复用，避免第二套目标日志。
- [CourseChecks.reference](https://github.com/yuhao1118/frc-2027/blob/55dab4e6d249cd1b7eee2434615ce337dbef8810/src/simtest/java/frc/robot/course/CourseChecks.java#L89-L153) 按原 Choreo 对齐时相、真值和估计。沿用该方法及退出后至少 0.50 s 的停车观察。

### r2 复核 Utility 入口与实验次序

| 候选复用点 | 核对结果与取舍 |
| --- | --- |
| [CourseOpModes](https://github.com/yuhao1118/frc-2027/blob/f3783822e2f1a04de2313350caf1d976974d3a19/src/main/java/frc/robot/opmode/auto/CourseOpModes.java) 与 [PracticeAuto](https://github.com/yuhao1118/frc-2027/blob/f3783822e2f1a04de2313350caf1d976974d3a19/src/main/java/frc/robot/opmode/auto/PracticeAuto.java) | 前者对普通项目同时注册 Utility 和历史 Auto，后者是包内基类。无申请的普通训练应照常运行，调参选项无申请必须停车。保留两个明确选择，沿用同一预览和装配，避免给普通训练加隐式网络开关。 |
| [SysIdOpModes](https://github.com/yuhao1118/frc-2027/blob/f3783822e2f1a04de2313350caf1d976974d3a19/src/main/java/frc/robot/opmode/utility/SysIdOpModes.java)、[ResponseOpModes](https://github.com/yuhao1118/frc-2027/blob/f3783822e2f1a04de2313350caf1d976974d3a19/src/main/java/frc/robot/opmode/utility/ResponseOpModes.java) 与 [RobotOpMode](https://github.com/yuhao1118/frc-2027/blob/f3783822e2f1a04de2313350caf1d976974d3a19/src/main/java/frc/robot/opmode/RobotOpMode.java) | 同包已有 Utility 分组范例，复用根图启动与结束。电压辨识和桌面响应有各自的动作与部署边界。新增调参入口只声明选项和调度，不把试调混进原有项目。 |
| [AutoFactory](https://github.com/yuhao1118/frc-2027/blob/f3783822e2f1a04de2313350caf1d976974d3a19/src/main/java/frc/robot/opmode/auto/AutoFactory.java) | `preview` 与 `segment` 已负责轨迹、准入和构造。通过一份映射复用已预热的三条标准路线，无需新增轨迹、公开 `PracticeAuto` 或重做 #27 的菜单。 |

历史折返的波动说明需要对照，无法确定合理增益步长。第一阶段用 ±5% 以内的小档验证通道和恢复。第二阶段先查基线重复性、跟踪变化与约束，再决定 SIM 是否值得尝试更有区分度的档位。两阶段分别留证，不将固定三轮当作五轮实验的前三轮。

### 07e1f9b 与独立验证

[新提交](https://github.com/yuhao1118/frc-2027/commit/07e1f9b167d25f8c49422c47d5665dedfde5ac9c) 已提供 `FieldAssembly.selectedShortCourse`，菜单测试也已区分长短场。沿用同一判断，只补调参选项的过滤和断言。#27 的 [CI 记录](https://github.com/yuhao1118/frc-2027/actions/runs/51871356150) 曾先后出现 Teleop 方向断言和 `DriveIOSimTest` 等待回执及里程计超时。同一 head 的后续重跑中，Build and test 与 Teleop simulation 均通过。该结论只覆盖 #27 基线。

2026-12-26 在独立 Java 进程使用 WPILib 原生后端和本机 RobotPy 客户端，端口 15810。按两条路线各 0、1、0 档发送模拟身份报文，每个窗口的 seq 为 1、2、2、3。24 次写入中 18 条不同请求与回显逐字一致。断开写端 1.7 s 后，只读客户端仍能读旧回显。该实验只验证传输，未启动机器人，未验证实际采用。

官方 `MockTunableBackend` 在重复写入相同字符串时修订号仍从 2 增至 3。同拍连续写两条，在更新后只读到最后一条。原生 NT4 回环中完全相同的连续值未产生新修订。两者都只能把修订号用作变化提示。六个调参与普通 Utility 的原生 ID 经 double 往返均失真，跨语言传输保留文本 ID。

## 2. 框架与工具的可用边界

| 版本与一手证据 | 采用与限制 |
| --- | --- |
| [wpilibsuite/allwpilib 4817543](https://github.com/wpilibsuite/allwpilib/blob/4817543253e343afcf2b630537e995d74d21db62/tunables/doc/tunables.md#tune-revision)，[本项目 GradleRIO](../../build.gradle) 为 2027.0.0-alpha-8 | 按本机同版本 Java 类核对 `Tunable.createConfig`、`TunableOption.ROBUST`、`Tunables.publish` 和 `TunableRegistry.getTuneRevision`。泛型支持字符串。选单条完整申请，避免从多个独立标量拼装控制参数。revision 只提示变化。 |
| [Mechanical-Advantage/AdvantageKit dad7620](https://github.com/Mechanical-Advantage/AdvantageKit/blob/dad7620d5fdee94bcc7be0ac3f1d56aa3d7ff03c/akit/src/main/java/org/littletonrobotics/junction/LoggedOpModeRobot.java#L640-L714)，[本项目依赖](../../vendordeps/AdvantageKit.json) 为 27.0.0-alpha-7 | `start` 早于 `robotPeriodic`，框架随后更新 Tunable。启动时可能先调用 `disabledPeriodic`。Commands v3 同版 `Scheduler.schedule` 先排队，`run` 才执行。只在已记录的禁用周期发窗口，首次执行命令时取值。 |
| [Logger.processInputs](https://github.com/Mechanical-Advantage/AdvantageKit/blob/dad7620d5fdee94bcc7be0ac3f1d56aa3d7ff03c/akit/src/main/java/org/littletonrobotics/junction/Logger.java#L569-L575) 与同版 `LoggedDriverStation` | DS 状态和原生 OpMode ID 可恢复。新增输入只补未覆盖的请求和外因。[Beta 1](https://github.com/Mechanical-Advantage/AdvantageKit/releases/tag/v27.0.0-beta-1) 已有原生 Tunable 记录与回放，当前任务不升级依赖。 |
| [yuhao1118/ascope 190d73c](https://github.com/yuhao1118/ascope/blob/190d73cda292eda921c7783877b712de619f4631/README.md#L176-L197) 0.4.0 与 [AdvantageScope 4d3a53d](https://github.com/Mechanical-Advantage/AdvantageScope/blob/4d3a53d138fb60f26f6543ca45bd9092c64a1147/src/hub/dataSources/wpilog/wpilogWorker.ts#L123-L132) 27.0.0-beta-2 | CLI 负责读数、对时与图形取证。用项目[已列出的 pyntcore 与 robotpy-wpilog](../../scripts/requirements-agent.txt) 提交申请、读取原始记录。保留标准 SFTP，工具不控制实车驾驶站。 |

**独立回环试验已观察到的现象。** Mac arm64 上用同版 Java 的 `TunableDouble`，声明默认 0.5、最小 0、最大 1，开启 ROBUST。RobotPy 经本机 NT4 依次写入 0.6、0.6、0.8、1.5、0.5。修订号依次为 1、1、2、3、4。2.65 s 时请求和回显同为 1.5，末次都为 0.5。相同值可能不产生新修订，元数据也不能替机器人拦截越界。

原始日志存在但只发布 0.933 s 的请求在桌面字段列表中消失，延长到 1.929 s 后可见。结合上述 `wpilogWorker` 的短字段处理，采用贯穿试验的状态字段和原始 WPILOG 复核。试验没有装配机器人。新字符串协议、续发、回放、MuJoCo 效果与实车网络仍待验证。

## 3. 三支队伍如何把参数交给实际动作

按[调研指南](../../docs/guidance/research.md)核对固定提交中与调参直接相关的生产调用。外队示例使用不同年代的框架，以下只借鉴决定发生的位置。

| 仓库与提交 | 查到的生产行为 | 本次取舍 |
| --- | --- | --- |
| frc1678/C2026-Public · `0f403dd` | [TunnelRollers](https://github.com/frc1678/C2026-Public/blob/0f403dd8f3ad1f7d0dbe0c1bd23b24c210f41677/src/main/java/frc/robot/subsystems/tunnelrollers/TunnelRollers.java#L20-L22) 打开调参。[MotorSubsystem](https://github.com/frc1678/C2026-Public/blob/0f403dd8f3ad1f7d0dbe0c1bd23b24c210f41677/src/main/java/frc/lib/bases/MotorSubsystem.java#L114-L169) 禁用时检查变化并更新主从 IO。 | 借用禁用时检查的时机。此处只换软件增益，无需设备配置重写。 |
| FRCTeam2910/2026CompetitionRobot-Public · `921c85b` | [OperatorDashboard](https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/util/OperatorDashboard.java#L15-L36) 区分两类修正。[SuperStructure](https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/subsystems/SuperStructure.java#L285-L300) 在动作中应用并记录目标。 | 候选按动作隔离，在实际消费点记录。未从工具类的存在推断全车在线 PID。 |
| Team254/FRC-2025-Public · `ae1aa58` | [AutoModeSelector](https://github.com/Team254/FRC-2025-Public/blob/ae1aa582b1cadb8462e6cb90718880d11a8f42b1/src/main/java/com/team254/frc2025/auto/AutoModeSelector.java#L313-L348) 接收路线。[Robot](https://github.com/Team254/FRC-2025-Public/blob/ae1aa582b1cadb8462e6cb90718880d11a8f42b1/src/main/java/com/team254/frc2025/Robot.java#L238-L301) 禁用期间核对和重建选择。 | 复用启动前确认和回执思路。[对位命令](https://github.com/Team254/FRC-2025-Public/blob/ae1aa582b1cadb8462e6cb90718880d11a8f42b1/src/main/java/com/team254/frc2025/commands/AutoAlignToPoseCommand.java#L20-L53) 的固定增益不能证明支持热调。 |

以上调用没有覆盖“AI 单写端、禁用窗口、采用快照、同进程复验、按源日志回退”的完整组合。组合后的行为由[本项目测试](test-plan.md)逐项验证。
