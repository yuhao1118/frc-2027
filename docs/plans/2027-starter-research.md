# 6766 方案调研与复查

这份记录保存执行方案的依据和验证边界。调研日期为 2026-11-30；本轮未修改机器人源代码、依赖或生成配置，未运行、部署机器人程序。

本轮修订按用户意见改用 Commands v2，增加 Houston 对比、双队号 IO 选择、定位辅助和 CANdle 灯效。当前方案在 [根目录](../../2027-starter-plan.md)，本文件同步记录新增依据。

## 1. 当前工程

当前目录有完整 Gradle 工程，但不是 Git 工作区。`build.gradle` 使用 `org.wpilib.GradleRIO 2027.0.0-alpha-7`、Java 25 和 SystemCore 目标。

主要输入文件：

- [构建配置](file:///Users/yuhao1118/frc-workspace/frc-2027/build.gradle)、[依赖目录](file:///Users/yuhao1118/frc-workspace/frc-2027/vendordeps)
- [机器人装配](file:///Users/yuhao1118/frc-workspace/frc-2027/src/main/java/first/robot/RobotContainer.java)、[机器人周期](file:///Users/yuhao1118/frc-workspace/frc-2027/src/main/java/first/robot/Robot.java)
- [Drive](file:///Users/yuhao1118/frc-workspace/frc-2027/src/main/java/first/robot/subsystems/drive/Drive.java)、[DriveIOCTRE](file:///Users/yuhao1118/frc-workspace/frc-2027/src/main/java/first/robot/subsystems/drive/DriveIOCTRE.java)
- [生成来源](file:///Users/yuhao1118/frc-workspace/frc-2027/generation/ctre/provenance.json)、[生成输入](file:///Users/yuhao1118/frc-workspace/frc-2027/generation/ctre/swerve.json)
- [现有回放边界说明](file:///Users/yuhao1118/frc-workspace/frc-2027/docs/ctre-swerve-comparison.md)

确认的工程事实：

- 命令仍导入 `org.wpilib.command2`，当前自动命令是 `AutonomousHold`。
- Phoenix 原生底盘已集成，生成器为 `corvus 26.70.0`；不能再把“移植生成器”当成尚未完成的全部工作。
- `DriveIOInputs` 只保存主循环读到的原生状态快照，没有每次 DAQ 的完整原始样本数组。
- `DriveIOSim` 由轮组速度推算航向，`ModuleIOSim` 使用 KrakenX60；缺少独立真值、轮胎滑移与视觉闭环。
- Vision 使用 Limelight，SIM/REPLAY 没有 PhotonVision 仿真后端。
- `HARDWARE_CONFIGURED`、`VISION_CONFIGURED` 均为 false，生成输入标为未标定。

## 2. 团队参考

只读分析父目录 `AdvantageKit6766` 的 **event-Houston** 分支，固定 commit：

`c0e639ad01e8b6747b85162626d15e9e8f0b1573`

父目录当前 HEAD 是 detached 状态；本轮没有 checkout 或修改该项目。

### 2.1 可复用经验

`commands/FollowTrajectory.java` 已把 Choreo 轨迹与 `FollowPoint` 接起来。`FollowPoint` 使用平移梯形速度规划及 ProfiledPID 航向控制，会用起始实测速度初始化状态。

这些经验适合沉淀成通用完成策略，但当前完成条件存在两个问题：

- 结束判断主要依据位置和角度，速度越大时动态位置容差越宽，不能代表已经稳定停车。
- 该命令自身没有时间上限，自动流程缺少明确的“收敛超时”结果。

方案保留速度连续初始化、位置/航向收敛，增加速度门槛、持续时间、超时和失败原因。

### 2.2 坐标转换问题

Houston `Drive.followTrajectory(SwerveSample)` 把场地坐标的前馈和 PID 输出转换为机器人速度时，传入的是：

`sample.getPose().getRotation()`

用于实际机器人执行的场地速度应按当前估计朝向转换。254 的 PathPlanner 控制器及 CTRE 2027 官方 Choreo 示例采用当前位姿或场地请求来处理这一关系。

**已确认的是代码差异和坐标关系；尚未确认的是它对 Houston 实车误差的贡献。** 本轮没有对应比赛日志、现场真值和控制 A/B 结果，不能把它写成整个赛季问题的已证实根因。

2027 回归测试需要在存在航向误差时，验证场地速度方向与模块输出，并比较旋转平移路径的表现。

### 2.3 前瞻与驾驶辅助

Houston `RobotState.getRobotPose(double lookaheadSeconds)` 按场地坐标速度外推平移，角速度的航向预测被注释。`AimSubsystem` 将此函数交给 GenericShooterResolver，用于运动中瞄准。

`RobotControl` 中 A 键结合摇杆平移与自动朝向，POV 90/270 使用 FollowPoint 到点后接定点操作；DriveCommands 已有 joystickDriveAtAngle。这些是新方案的方法和按键生命周期依据。

方案保留上述场景，起始工程只实现定位查询、包含航向的短时预测、到点控制和朝向驾驶。目标、控制器和退出结果按命令实例保存，避免共享可变静态控制器；Tag 点位与目标选择留到开题后。

### 2.4 灯效

Houston `Light` 直接持有 Phoenix 6 CANdle，CAN ID 为 50，板载灯 0–7、左条 8–37、右条 38–67。LightConstants 配置 GRB、0.5 亮度，并提供红/绿/蓝/白/黄/青/品红等颜色。

确认的局限：

- 当前只有 ALLIANCE、AIM、READY 三种逻辑状态，分别使用联盟色、品红和绿色，没有独立 LightsIO。
- 联盟颜色只在构造时计算，未知联盟默认红；periodic 在逻辑 state 变化时更新灯带，后续联盟变化未驱动重新渲染。
- kCandleLightNum 为 38，与两个外接区间共 60 灯不一致。新方案从 profile 统一定义区间及总长度，不复制此数字。
- setStateCommand 和 setLightColor 没有灯效资源仲裁或任务生命周期，其他命令可以覆盖全局状态。

因此新版灯效明确了任务类型、效果、语义颜色、分区和释放句柄。默认联盟色会随有效 DS 数据更新，未知联盟使用中性色；真实灯带范围与方向由两台机器人的 profile 分别提供。

### 2.5 IO 对比

Houston ModuleIO、GyroIO 和 VisionIO 已按 REAL / SIM / REPLAY 选实现；VisionIO 在 REAL 中创建三个 PhotonVision 相机，在 SIM 中创建对应 PhotonVisionSim。

Houston 使用 WPILib 2026.2.1、Java 17、AdvantageKit 26.0.2 和 PhotonLib v2026.3.4；Drive 使用 FD 250 Hz / CAN 100 Hz 采样及上层 SwerveDrivePoseEstimator。本次对比表依据这些源码和 vendor 文件，不将当前 frc-2027 的原生位姿快照当作 Houston 的实现。

新增队号选择位于模式选择之前。相同硬件使用参数化的同一 IO 类，差异硬件才替换 IO；registry/profile 初始化不能同时创建两台机器人的设备。

## 3. 强队与官方实现

### 3.1 254

已 clone 并分析 [FRC-2025-Public](https://github.com/Team254/FRC-2025-Public)，commit：

`ae1aa582b1cadb8462e6cb90718880d11a8f42b1`

- [DriveSubsystem](https://github.com/Team254/FRC-2025-Public/blob/ae1aa582b1cadb8462e6cb90718880d11a8f42b1/src/main/java/com/team254/frc2025/subsystems/drive/DriveSubsystem.java)：Phoenix 后端；路径控制使用独立 10 ms Notifier；前馈与反馈分离。
- [DriveIOHardware](https://github.com/Team254/FRC-2025-Public/blob/ae1aa582b1cadb8462e6cb90718880d11a8f42b1/src/main/java/com/team254/frc2025/subsystems/drive/DriveIOHardware.java)：250 Hz 里程计、telemetry callback、Pigeon 角速度与模块日志。
- [SwerveSetpointGenerator](https://github.com/Team254/FRC-2025-Public/blob/ae1aa582b1cadb8462e6cb90718880d11a8f42b1/src/main/java/com/team254/lib/pathplanner/util/swerve/SwerveSetpointGenerator.java)：该仓库包含 PathPlanner 分支的生成器源码；搜索未发现机器人代码直接实例化它，不能称为“254 实车一定使用这份生成器”。
- [DriveIOSim](https://github.com/Team254/FRC-2025-Public/blob/ae1aa582b1cadb8462e6cb90718880d11a8f42b1/src/main/java/com/team254/frc2025/subsystems/drive/DriveIOSim.java)：5 ms 仿真，集成 MapleSim，区分仿真物理状态。

本轮进一步检查：

- [RobotState](https://github.com/Team254/FRC-2025-Public/blob/ae1aa582b1cadb8462e6cb90718880d11a8f42b1/src/main/java/com/team254/frc2025/RobotState.java) 的 getPredictedFieldToRobot 使用实测机器人坐标速度，通过 Twist2d 预测平移与航向。新方案采用该模型，按 2027 数学 API 适配。
- [DriveMaintainingHeadingCommand](https://github.com/Team254/FRC-2025-Public/blob/ae1aa582b1cadb8462e6cb90718880d11a8f42b1/src/main/java/com/team254/frc2025/commands/DriveMaintainingHeadingCommand.java) 允许驾驶员转向输入接管，重新保持时刷新朝向目标。
- [AutoAlignToPoseCommand](https://github.com/Team254/FRC-2025-Public/blob/ae1aa582b1cadb8462e6cb90718880d11a8f42b1/src/main/java/com/team254/frc2025/commands/AutoAlignToPoseCommand.java) 以实测速度初始化位置/航向控制，到点附近减小前馈，提供通用停靠参考。
- [LedSubsystem](https://github.com/Team254/FRC-2025-Public/blob/ae1aa582b1cadb8462e6cb90718880d11a8f42b1/src/main/java/com/team254/frc2025/subsystems/led/LedSubsystem.java) 与 [LedFactory](https://github.com/Team254/FRC-2025-Public/blob/ae1aa582b1cadb8462e6cb90718880d11a8f42b1/src/main/java/com/team254/frc2025/factories/LedFactory.java) 分开硬件、效果和业务状态，提供常亮、闪烁及进度接口。该版本 setPercentageFull 构造像素数组后没有下发 IO，因此只参考进度接口，不能直接复制并声称能显示进度。

本轮 `Team254/FRC-2026-Public` 返回 404，未定位到可分析的官方 2026 机器人仓库。实施时可再次检查新公开材料，不能用 2025 源码冒充 2026。

### 3.2 1678

已 clone 并分析：

- [C2025-Public](https://github.com/frc1678/C2025-Public)，commit `413a90e6e4c61083dc9497a07ede19749744192e`
- [C2026-Public](https://github.com/frc1678/C2026-Public)，commit `0f403dd8f3ad1f7d0dbe0c1bd23b24c210f41677`

2025 的 `followChoreoTrajectory` 主要把样本位姿传给 PID 到点请求。2026 则叠加 Choreo 的 `vx/vy/omega` 与位姿反馈，使用 BlueAlliance 的 FieldCentric 请求。

[2026 DriveConstants](https://github.com/frc1678/C2026-Public/blob/0f403dd8f3ad1f7d0dbe0c1bd23b24c210f41677/src/main/java/frc/robot/subsystems/drive/DriveConstants.java) 记录了目标、当前位姿、平移/航向误差、速度前馈、PID 输出和实测速度，值得采用这种日志内容。

这段实现使用共享的可变控制器和 v2/SmartDashboard API；默认方案复用控制思路与观测字段，不整套复制其结构。

本轮进一步检查：

- [KinematicHelpers](https://github.com/frc1678/C2026-Public/blob/0f403dd8f3ad1f7d0dbe0c1bd23b24c210f41677/src/main/java/frc/lib/math/KinematicHelpers.java) 提供一阶和二阶预测；Drive 使用滤波加速度作二阶位姿近似。Drive 同时提供 getLookAheadPose，按实测速度预测平移和航向；起始工程采用恒速度模型，暂不加入二阶模型。
- [LEDs](https://github.com/frc1678/C2026-Public/blob/0f403dd8f3ad1f7d0dbe0c1bd23b24c210f41677/src/main/java/frc/robot/subsystems/leds/LEDs.java) 根据定位新鲜度、Pigeon 连接和操作状态提交灯效。
- [LEDsConstants](https://github.com/frc1678/C2026-Public/blob/0f403dd8f3ad1f7d0dbe0c1bd23b24c210f41677/src/main/java/frc/robot/subsystems/leds/LEDsConstants.java) 定义板载、背部、侧面分区；LightsSubsystem 对区间冲突选择新/旧状态，支持 CANdle 和 Sim IO。新方案借鉴分区与状态覆盖，增加明确的优先级和作用期限。

### 3.3 Phoenix 与 PathPlanner

已分析 Phoenix 官方 `2027_alpha7` 示例分支，commit：

`110f8c352685ae8258cbdf9b90f5cdf674e4c8e9`

- [Choreo 示例](https://github.com/CrossTheRoadElec/Phoenix6-Examples/blob/110f8c352685ae8258cbdf9b90f5cdf674e4c8e9/java/SwerveWithChoreo/src/main/java/first/robot/subsystems/CommandSwerveDrivetrain.java) 在样本速度上叠加 X/Y/θ PID，并传入模块轮力。
- 本地已缓存的 Phoenix `26.70.0-alpha-2` source jar 确认有 `SwerveModule.ModuleRequest`、`SwerveModule.apply(...)`、`registerTelemetry(...)`。
- `ApplyRobotVelocity` 不自动离散化；场地请求有不同处理，因此不能套用同一离散化规则。
- `registerTelemetry` 在 native 状态锁内回调，应只复制数据并入队，避免长计算、阻塞 IO 和直接写日志。
- 已下载检查 PathPlanner `2027.0.0-alpha-4.1` source jar。生成器使用 `ChassisVelocities`、`SwerveModuleVelocity`，明确要求输入输出不要额外离散化。
- PathPlanner `FollowPathCommand` 和 Choreo `AutoFactory` 导入 `org.wpilib.command2`。根据本轮用户意见，全工程采用 Commands v2，直接复用 Choreo 的命令和事件接口，不再规划 v3 包装。
- Phoenix `26.70.0-alpha-2` source jar 包含 CANdle、SolidColor、StrobeAnimation、ColorFlowAnimation、EmptyAnimation。CANdle 构造函数需要 CAN ID 与 CANBus，动画槽 0–7；灯索引为闭区间，0–7 是板载灯，外接灯从 8 开始。

许可证处理：254 根目录是 MIT，PathPlanner 及复制的第三方代码要保留各自许可证与文件头。1678 两个 checkout 本轮未找到根许可证，默认作为参考，不直接复制其大段源码。当前 2026 参考工程中的 GPL 文件也不能因来自本队仓库而删除原声明。

## 4. 依赖与限制

官方入口已经核实：

- [WPILib alpha-8 发布说明](https://github.com/wpilibsuite/allwpilib/releases/tag/v2027.0.0-alpha-8)：alpha-7 的 Java vendor 大多兼容，SystemCore image 14+。
- [SystemcoreTesting 兼容矩阵](https://github.com/wpilibsuite/SystemcoreTesting)：列出本方案采用的 Phoenix、AKit、PathPlanner、Choreo 和 Photon 开发版关系。
- [AdvantageKit 2027 说明](https://github.com/wpilibsuite/SystemcoreTesting/blob/main/AdvantageKit.md)：目前只提供 skeleton 模板；alpha-7 修复日志及 replay-watch 相关问题。
- [CTRE 兼容说明](https://github.com/wpilibsuite/SystemcoreTesting/blob/main/CTR-Phoenix.md)：`26.70.0-alpha-2` 匹配 `26.70.X` 固件。
- [PathPlanner vendor JSON](https://3015rangerrobotics.github.io/pathplannerlib/PathplannerLibSystemCoreAlpha.json)
- [Choreo vendor JSON](https://choreo.autos/lib/ChoreoLib2027Alpha.json)
- [Photon 固定开发版 JSON](https://github.com/PhotonVision/photonvision/releases/download/Dev/photonlib-v2027.0.0-alpha-2-90-g36248706.json)，SHA256：`15e819c2a183dab491354d25486c8b24e9195ea947828764d8e923b83c4ca053`

技术依据：

- 本地 WPILib alpha-7 source jar 已确认 `org.wpilib.system.RobotController.getTeamNumber()` 返回主控配置的队号，未知为 0。
- 本地 Commands v2 source jar 已确认 CommandScheduler.setPeriod 调整 watchdog 周期，以及 onCommandInitialize / onCommandFinish / onCommandInterrupt 回调；中断回调可以带 Optional 中断者。
- v2 Scheduler.run 会调用所有已注册 Subsystem 的 periodic。方案显式组织统一输入/定位更新，避免依赖子系统遍历顺序或重复融合。
- [PathPlanner generator](https://pathplanner.dev/pplib-swerve-setpoint-generator.html)：转向、驱动力、摩擦约束以及离散化规则。
- [AdvantageKit 高频里程计](https://docs.advantagekit.org/getting-started/template-projects/high-frequency-odometry/)：实验显示高频采样改善重复性更明显，不支持“高频就一定绝对精确”的结论。
- [AdvantageKit Vision 模板](https://docs.advantagekit.org/getting-started/template-projects/vision-template/)：逐观测记录、标准差调整、过滤原因和 Photon 仿真。
- [Photon 位姿估计](https://docs.photonvision.org/en/latest/docs/programming/photonlib/robot-pose-estimator.html)：每相机独立估计、MultiTag 和航向辅助。
- [AI Coding 参考文档](https://bytedance.larkoffice.com/wiki/DOuvwgYR8iD3OnkPBBlca12dn78)：本轮已读取全文，采用项目知识导航与 Spec 资产分工。

仍需实施或实车验证的边界：

- 本机未在默认 `~/.wpilib` 位置发现安装，尚未运行 Gradle 验证 alpha-8 工具链。实施应先检查已有 JDK、Gradle 与缓存，再安装缺少部分。
- 未验证四个模块目标适配在 Phoenix 内部优化后的角度、速度、前馈一致性；必须覆盖零速转向、180° 反向、角度 wrap 和取消。
- 未确认队伍实际 CAN FD / CANivore、Phoenix Pro 授权、Falcon/转向电机型号、IMU 安装和相机方案。默认实现支持非 Pro 电压模式，这些信息进入标定配置。
- MapleSim 主分支和官方材料已检查，本轮未核实可直接装入该 alpha 工具链的 2027 release。默认方案采用可移植物理模型；实施若找到兼容正式包，可通过 simulation 接口替换。
- 新增可回放估计器会改变当前“原生位姿快照”边界，历史日志缺少原始样本，不能完整重算；应识别日志 schema 并明确支持范围。
- Phoenix `ModulePositions` 已经过原生轮径/耦合换算。重算融合参数可以直接消费它们；重算硬件标定还必须保留驱动转数、转向数据、换算配置与信号时间质量，不能仅给这些位置字段改名为“原始编码器”。
- 2027 正式 API、官方场地、完整赛场部署和真实跟踪精度没有本轮证据。方案中的数值为验收提案。
- 物理仿真用于检验算法与模型，不等同于真实地毯、装配和轮胎磨损。实车验收需要独立位置基准或测量标记。
- 第二台机器人的真实队号和差异参数尚未提供，方案预留第二项 profile，实施时填写；不虚构队号或将未知队号默认为 6766。
- CANdle 固件、实际灯带型号与 RGB/GRB/RGBW 顺序、长度、方向和亮度要逐台核对。源码 API 可用不等于已验证两台实车灯效。
- 3 cm 定位 RMS、5 cm 停点等数值仍是验收目标；新增预测、辅助和灯效均尚未实施。

## 5. 两轮复查

第一轮按六条 review 意见检查：全工程改为 Commands v2，对比表补充 Houston；新增队号/profile、短时预测及辅助命令、CANdle 任务/效果/颜色和相应验收。

第二轮按独立读者视角检查配置与生命周期：未知队号不创建运动设备，回放使用原日志 profile；预测不改写定位结果；按键结束释放灯效，动画切换清理占用槽；灯效优先级属于任务仲裁，不是 v2 Scheduler 的整数优先级。

按住式对位通过 DriveToPose 的到位后保持选项实现，直到松键或手动接管。不能让一次性到点命令自然结束后，在按钮仍按住时立即恢复默认驾驶；Houston 的 POV 到点后持续锁轮也支持这一使用场景。

形态扫描后压缩开头，补充模块扩展、约束解算和常量同步三个例子。保留架构 Mermaid、目录树和验收表：它们是本次设计 review 的对象。用户要求本地 Markdown，因此不执行飞书配色、画板转换或截图占位流程。

下面记录写作规则检查。技术方案需要展示目录、依赖和验收契约，相关细节保留；本轮不生成尚未经用户确认的新控制代码。

| 规则 | 结论与依据 |
|---|---|
| G1 | 已查，未命中；开头明确 v2、双机器人、定位辅助与灯效 |
| G2 | 已查，未命中；按结论、依据、设计和实施顺序推进 |
| G3 | 已查，未命中；赛季机构、官方场地和实车标定明确分期 |
| G4 | 已查，未命中；保留未知队号、定位无效、超时及前馈/融合边界 |
| G5 | 已查，未命中；主方案为六个章节，证据单独组织 |
| G6 | 按 lark-doc-less-ai-tone 的 R1–R15 单独检查，改动记录见文末 |
| G7 | 未代验；作者可在 review 时检查是否能独立说明技术选择 |
| G8 | 已查，未命中；两轮检查与修正记录见本节 |
| G9 | 已查，未命中；规则逐项有记录 |
| G10 | 已查，未命中；执行顺序是用户本轮要求，保留 |
| G11 | 已查，未命中；现状比较、路径流程、日志问题和验收采用不同叙事入口 |
| G12 | 已查，未命中；职责、双机器人、灯效、定位辅助和验收各有独立问题 |
| G13 | 已查，未命中；架构/底盘/验收/实施为 P0，背景与细节对照为 P1 |
| P1 | 已查，未命中；开头未堆代码行与元信息 |
| P2 | 接受现状；目录和 API 契约是本次 review 对象，行级证据在本记录 |
| P3 | 已查，未命中；组合比较表、架构图、目录树、机制段落、流程表 |
| P4 | 已查，未命中；各载体分别表达选择、关系、结构、行为和验收 |
| P5 | 已查，未命中；解释条目有短标题及最多三层从属信息 |
| P6 | 不适用；未使用飞书高亮或多组结论块 |
| P7 | 接受现状；Markdown 流程表用阶段前缀表达分组，不伪造 rowspan |
| P8 | 不适用；不需要在本地计划单元格中嵌代码组件 |
| P9 | 已查，未命中；按 FRC 读者背景，在首次出现处解释前馈、真值与周期区别 |
| P10 | 已查，未命中；现状比较可横向定位，依赖表用于版本选择 |
| P11 | 已查，未命中；完整路径流程覆盖准备、执行、结束与失败输出 |
| P12 | 已查，未命中；Houston 分段停点和日志诊断作为具体例子 |
| P13 | 已查，未命中；并列信息用表格或条目表达 |
| P14 | 已查，未命中；正文按短段组织，长结构用代码块 |
| P15 | 不适用；本地 Markdown 保留 Mermaid，不转飞书画板 |
| P16 | 已查，未命中；架构图表达目标数据流，未用模拟截图充当运行证据 |
| P17 | 已查，未命中；六个正文一级章节，新增内容在二级章节内 |
| P18 | 接受现状；review 必须看到候选版本、未实测阈值与验证边界，不能隐藏不确定性 |
| P19 | 不适用转换部分；用户明确只要本地 Markdown |
| P20 | 已查，未命中；本轮生成后按完整规则检查 |
| P21 | 接受现状；本地技术 review 不添加无助于判断的 emoji 或表头配色 |
| P22 | 已查，未命中；开头仅一次主张，证据与设计各自组织 |
| T1 | 已查，未命中；路径执行和实施阶段均有完整步骤表 |
| T2 | 不适用新代码列；本轮只做方案，不编写假装已实现的控制代码 |
| T3 | 已查，未命中；流程列清楚表达输入、执行者、输出与失败处理 |
| T4 | 已查，未命中；队号选择与轨迹执行表可复述输入、动作和失败分支 |
| T5 | 不适用；尚未实施，不制作或占位虚构仿真运行截图 |
| T6 | 接受现状；本地 Markdown 用阶段分组，列按 review 问题裁剪 |
| T7 | 已查，未命中；准备、控制、结束与交付采用与实际职责对应的说明 |
| T8 | 已查，未命中；两轮复查包括流程完整性和陌生读者复述检查 |

本轮留下的 review 项是架构选择和验收门槛，尚未进入代码实施。

### 5.1 句子清理

完成内容修订后，按用户点名的 lark-doc-less-ai-tone 锁定全文框架，再按 R1–R15 检查。只有三处句子改动，技术术语、枚举、数字和验收条件保留。

| 规则 | 检查结果 |
|---|---|
| R1 虚立误解 | 已查，未命中；生成器不重复解算、预测不写回定位均是实际设计约束 |
| R2 密集顿号 | §3.1 将生成器职责改为两个分句，设备配置、反馈比例、耦合补偿和模块控制全部保留 |
| R3 相邻句同骨架 | 已查，未命中；表格中的操作步骤和并列要求不按此条改写 |
| R4 破折号揭晓 | 已查，未命中 |
| R5 空转引导 | §3.3 删除“重点检查以下项目”提示语，保留按两台分别标定验证的判断和全部列表 |
| R6 序数小标题 | 已查，未命中；现有数字层级标题保留 |
| R7 理想化人格 | 已查，未命中 |
| R8 空转名词 | 已查，未发现独立命中；同一生成器句子仅按 R2 处理一次 |
| R9 空泛起手 | 已查，未命中 |
| R10 翻译腔 | §1.2 按 R10a 缩短“候选组合”前的长定语，兼容范围与后续验证动作保留 |
| R11 零主语评论 | 已查，未命中 |
| R12 修辞包装 | 已查，未命中；profile、日志契约和校验和有实际配置/数据含义 |
| R13 空泛链路 | 已查，未命中 |
| R14 抽象动作 | 已查，未命中；各段明确主体、输入与结果 |
| R15 宣传属性 | 已查，未命中 |

清理前后自动核对：标题、表格、列表和代码块逐字一致，行数和数字序列一致；全方案没有遗留的 v3、Mechanism 或 Mounted/Yielded 方案描述。本地引用及原路径的方案入口均检查通过。

最终形态扫描没有长段落信号。保留执行步骤表、技术名词和架构 Mermaid；这些是 review 所需的信息。AI 文档章节虽被脚本识别为连续段落，实际包含日志对照表和诊断案例，不为改变形式再拆分内容。

### 5.2 辅助范围收敛

本轮针对“辅助能力是否过多”重新核对源码。上一版将状态查询、几何计算和组合包装列成 11 个条目，超出了起始工程需要。

254 的 RobotState 有当前/历史查询和速度预测，DriveMaintainingHeadingCommand、AutoAlignToPoseCommand 提供朝向与到点控制。1678 的 Drive 有 getLookAheadPose 等预测方法，DriveConstants 有 PID 到点控制；Houston 有 FollowPoint 和 joystickDriveAtAngle。

[254 PathfindingAutoAlignCommand](https://github.com/Team254/FRC-2025-Public/blob/ae1aa582b1cadb8462e6cb90718880d11a8f42b1/src/main/java/com/team254/frc2025/commands/PathfindingAutoAlignCommand.java) 依赖 ReefBranch、ScoringLocation、得分高度和机构准备状态，属于有明确赛季规则的组合实现，不能据此要求 2027 起始工程提前实现同等范围。

据此收敛为四项：Localization 当前/历史查询、一个恒速度预测、DriveToPose、DriveWithHeading。到位后保持成为 DriveToPose 的选项；面向目标成为角度 supplier 的计算；几何工具不另建模块。Tag 点位、最近目标选择、寻路和二阶预测均不列入本次交付。

第一轮同步修改 §1.1 对比、目录、§3.4、验收与实施范围；第二轮检查按住到位保持、松键释放灯效、手动接管和定位时效要求仍保留。句子按 R1–R15 检查，技术术语和验收数值不作修辞清理。
