# 调研记录

调研问题：(1) 当前位姿从哪里读，`Drive` 是不是唯一读取源；(2) 把读取、缓存和预测从 `Drive` 拆到独立模块时，强队怎样划分“融合”与“读取”。对照 254、2910、1678 和本项目历史。基线：`main` `39cc5b6`。

## 1. 本项目现状

### 1.1 融合和读取都在 Drive

- [Drive.java](../../src/main/java/frc/robot/subsystems/drive/Drive.java) 第 57 行创建包内私有的 `DrivePoseEstimator`；`src/main/java` 中 `new DrivePoseEstimator(` 只有这一处。
- `Drive` 对外提供 `getPose()`、`getRotation()`、`getVelocity()`（第 164–174 行），`sampleHeading()`（第 182 行），`poseHealthy()`、`posePrecise()`（第 187、192 行），以及 `addVisionObservation()`（第 177 行）和 `resetPose()`（第 259 行）。
- `getPose()` 每次直接返回估计器的当前值（`Drive.java` 第 164–166 行 → [DrivePoseEstimator.java](../../src/main/java/frc/robot/subsystems/drive/DrivePoseEstimator.java) 第 218–224 行），没有为读取方保存快照。
- 估计器内部有 1.5 s 的位姿与航向历史（`DrivePoseEstimator.java` 第 49–52 行），只用于视觉按曝光时刻融合（第 157 行）和视觉单标签解算的历史航向辅助（第 251–253 行）。
- 预测 `predict(horizon)`（`DrivePoseEstimator.java` 第 265–285 行）是包内私有方法，`Drive` 没有转发。生产代码没有调用方，只有 `DrivePoseEstimatorTest` 使用。实现是恒定速度的 SE(2) 积分，前瞻上限 250 ms，输入年龄超过 100 ms 时返回空；`inputAge` 只记录，不参与计算。

### 1.2 读取方（生产代码）

| 读取方 | 读取内容 | 位置 |
| --- | --- | --- |
| `DriveToPose` | `posePrecise`、`getVelocity`、`getRotation`、`getPose` | `commands/drive/DriveToPose.java` 第 118、122、130、141、185 行 |
| `DriveWithHeading` | `getVelocity`、`poseHealthy`、`getRotation` | `commands/drive/DriveWithHeading.java` 第 42、57、69、71 行 |
| `FollowTrajectory` | `getPose`、`getVelocity`、`getRotation` | `commands/drive/FollowTrajectory.java` 第 101、103 行 |
| `TeleopDrive` | `getRotation` | `commands/drive/TeleopDrive.java` 第 41 行 |
| `CharacterizeDrive` | `poseHealthy` | `commands/drive/CharacterizeDrive.java` 第 98 行 |
| `WheelRadiusCalibration` | `poseHealthy`、`rawHeading` | `commands/drive/WheelRadiusCalibration.java` 第 35、51、58、59 行 |
| `ControlBindings` | `getRotation` | `controls/ControlBindings.java` 第 53、88 行 |
| `RobotContainer` | `drive::getPose`（道具可视化）、`drive::poseHealthy`、`drive::posePrecise`（灯效） | `RobotContainer.java` 第 72、75、93、95 行 |
| `VisionAssembly`、`Vision` | `drive::sampleHeading`、`drive.addVisionObservation` | `subsystems/vision/VisionAssembly.java` 第 32 行、`Vision.java` 第 65 行 |

`Drive` 自己也读自己的估计器：`runVelocity`、`stopWithX`、`characterize` 用 `poseHealthy()` 判断是否放行，`seedGenerator` 用 `getVelocity()`（`Drive.java` 第 97、137–146、149、218 行）。

### 1.3 Drive 之外的位姿类数据

| 数据 | 来源 | 是否有代码读取 |
| --- | --- | --- |
| Phoenix 内部位姿 | `DriveIOPhoenix.java` 第 209 行 `in.pose = state.Pose`，随 `Drive/State` 记录 | 没有，只作诊断 |
| 仿真真值 | `DriveIOSim.java` 第 98 行 `Simulation/GroundTruth` | 没有，只记录 |
| 纯里程计位姿 | `DrivePoseEstimator.java` 第 294 行 `Drive/OdometryOnly` | 没有，只记录 |
| 单相机观测位姿 | `Vision.java` 第 80 行 `Vision/<相机>/ObservedPose` | 没有，只记录；合格帧经 `drive.addVisionObservation` 进入融合 |
| 陀螺原始航向 | `Drive.java` 第 249–251 行 `rawHeading()` | `WheelRadiusCalibration`，用于标定，不是估计位姿 |

结论：估计位姿的读取源只有 `Drive`。其余位姿类数据只出现在日志里，或者经 `Drive` 暴露。

### 1.4 历史：12 月 10 日的两次相反调整

| 时间 | 提交 | 内容 | spec |
| --- | --- | --- | --- |
| 13:43 | `349d017` | `Localization` 由 `RobotContainer` 创建，注入 `Drive` 与 `Vision`；融合和读取都在 `Localization` | [Localization 装配归属](../20261210-localization-ownership/spec.md)，Lite，已完成 |
| 17:59 | `93b3d78` | 估计器移入 `Drive`（`DrivePoseEstimator`），删除 `localization/`；读取入口改为 `Drive` 的方法 | [Drive 位姿估计器](../20261210-drive-pose-estimator/spec.md)，Full，r1 已确认 |

后一份 spec 第 1 节记录的理由：上一份方案让位姿的提供方变成 `Localization`，不是底盘；254、1678 和本项目 2026 赛季代码都把估计器放在底盘。

本次设想与被删除的 `Localization` 不同：`Localization` 同时负责融合和读取；本次设想把融合留在 `Drive`，只把读取、缓存和预测拆出去。

## 2. 254（2025，`ae1aa58`）

- 融合在底盘：`DriveIOHardware` 继承 CTRE 的 `SwerveDrivetrain`，估计器随底盘类留在 IO（`DriveIOHardware.java` 第 84 行 `resetPose`、第 92–98 行 `addVisionMeasurement`）。
- 读取在 `RobotState`：`RobotContainer.java` 第 235 行创建；`RobotState.java` 第 46–47 行持有 `fieldToRobot` 缓冲，长度 1.0 s（`LOOKBACK_TIME`，第 26 行）。
- 底盘发布：`DriveIOHardware.java` 第 110–116 行的遥测回调调用 `robotState_.addOdometryMeasurement(时间戳, 位姿)`。
- 读取接口：`getLatestFieldToRobot()`（第 154–156 行）、`getFieldToRobot(timestamp)`（第 194–196 行）、`getPredictedFieldToRobot(lookaheadTimeS)`（第 164–175 行，最新位姿加速度乘前瞻时间）。
- `DriveSubsystem` 没有位姿读取方法，只有 `resetOdometry`（第 220 行）和 `addVisionMeasurement`（第 237 行）。它自己需要位姿时也读 `RobotState`（`DriveSubsystem.java` 第 120、188 行）。
- 使用方：上层状态机用预测位姿（`SuperstructureStateMachine.java` 第 488 行）；对位、保向、寻路命令读最新位姿（`AutoAlignToPoseCommand.java` 第 62 行、`DriveMaintainingHeadingCommand.java` 第 106 行、`PathfindingAutoAlignCommand.java` 第 229 行）；视觉读历史位姿（`VisionSubsystem.java` 第 53、55、243 行）。

结论：254 的划分是“底盘负责融合，`RobotState` 负责缓存、预测和对外读取”，与本次设想一致。[Drive 位姿估计器的调研](../20261210-drive-pose-estimator/research.md) 第 1 节记录的是 254 的融合位置，没有记录它的读取方在 `RobotState`。

## 3. 2910（2026，`921c85b`）

- `RobotState.java` 第 12 行起：保存 `fieldToRobot` 和场地相对速度；`addPoseObservation`（第 30–40 行）、`addOdometryMeasurement`（第 42–44 行）、`getFieldToRobotPose()`（第 47–49 行）。
- 送入方：`SwerveIOCTRE.java` 第 167 行调用 `robotState.addPoseObservation(...)`。
- 这份 `RobotState` 没有时间缓冲，也没有预测。

结论：读取方独立于底盘，采纳这一划分。没有预测实现可供对照。

## 4. 1678（2026，`0f403dd`）

- `src/main/java` 下没有 `RobotState` 类；`Drive` 提供位姿并转发视觉观测（见 [Drive 位姿估计器的调研](../20261210-drive-pose-estimator/research.md) 第 2 节）。

结论：与本项目现状相同，不采用。

## 5. 差异与缺口

| 项 | 本项目现状 | 254 | 本次设想 |
| --- | --- | --- | --- |
| 融合 | `Drive` 内的 `DrivePoseEstimator` | 底盘 IO | 不变，留在 `Drive` |
| 对外读取 | `Drive` 的方法 | `RobotState` | 新模块 |
| 缓存 | 估计器内部 1.5 s 历史，只供视觉融合使用 | `RobotState` 1.0 s 缓冲 | 新模块缓存 |
| 预测 | 有实现，没有生产调用方 | 上层状态机使用 | 新模块提供 |

缺口：

- 本项目目前没有需要预测位姿的使用方。分支 `feature/1778-2025-superstructure` 的 `superstructure/` 下没有调用位姿读取方法；该分支的 `ReefGeometry.compute` 接收位姿和 `precise` 两个参数，调用方未在本次调研中追踪。
- 254 的估计器在 CTRE 底盘类内，没有“主线程用原始轮组批次融合后再发布”的实现。发布点需要本项目自己定义。
- 命名：`org.wpilib.driverstation.RobotState` 已被 7 个文件 import（`Drive.java` 第 18 行、`DriveAssembly.java` 第 7 行、`TeleopDrive.java` 第 12 行、`ControlBindings.java` 第 20 行、`RobotContainer.java` 第 36 行、`RobotContainerTest.java` 第 26 行、`SuperstructureTest.java` 第 17 行）。新类如果也叫 `RobotState`，这些文件要在正文中写包全名，不符合根 AGENTS 第 5 节的 import 规则。
- 254 和 2910 的 `src/main/java` 下没有任何文件 import WPILib 的 `RobotState`，它们用 `DriverStation` 的静态方法查询驾驶站状态，所以没有遇到同名问题。本项目使用的 2027 alpha-8 中，`org.wpilib.driverstation.DriverStation` 只有 `getGenericHID`、`getGamepad`、`startDataLog` 等静态方法，`isEnabled`、`isDisabled`、`isTeleopEnabled` 只在 `org.wpilib.driverstation.RobotState` 上（`javap` 核对）。本项目不能照搬它们改用 `DriverStation`，改为在两者都要用的文件里静态导入需要的驾驶站状态方法。

## 6. RobotContainer 的两个构造器（2026-12-13 用户提问）

现状（`main` `39cc5b6`；本次改动只给两个构造器各增加了一个 `RobotState` 参数）：

| 构造器 | 调用方 | 做什么 |
| --- | --- | --- |
| `RobotContainer(Mode, DriveConfig, VisionConfig, LightsConfig, ElevatorConfig)` | `Robot.java` 第 43 行，生产的唯一入口 | 按运行模式调用各模块的 `*Assembly.create(mode, ...)`，由 Assembly 选择 IO。SIM、REPLAY、COMBAT_A、COMBAT_B 都走这一个构造器 |
| `RobotContainer(Drive, DriverControls, VisionIO, Field, Elevator)` | 只有 `RobotContainerTest` 第 101 行 | 接收测试预先建好的对象（`FakeDriveIO` 支撑的 `Drive`、假手柄 IO、`VisionIO` 桩、`FakeElevatorIO`）；`Vision` 和 `Lights` 在构造器里直接创建 |

- 两个构造器不是“实车”和“仿真”的区分。仿真和回放在生产里走第一个构造器，IO 的差异由各模块的 Assembly 按 `Mode` 选择。第二个构造器是测试的注入入口，让 `RobotContainerTest` 能用替身 IO 驱动真实的绑定和命令。
- 两个构造器在装配之后的连接语句完全重复：`Superstructure`、`RobotVisualizer`、`GamePieceVisualizer`、`AutoFactory`、`lights.installPersistent`、`ControlBindings.install` 各写了一遍（`RobotContainer.java` 第 73–81 行和第 101–108 行）。以后只改其中一处，测试验证到的就不是生产的连接方式。
- 第一个构造器上方的注释写的是“实车装配”，实际覆盖全部运行模式，名称容易误解。

统一方案（用户 2026-12-13 确认在本分支实施，即本 spec 的 r4）：

- 只保留一个负责连接的构造器，接收已经装配好的模块（例如一个 `Modules` 记录：`drive`、`controls`、`vision`、`field`、`elevator`、`lights`）和 `RobotState`。`Superstructure`、可视化、`AutoFactory`、灯效常驻任务和绑定只在这里连接一次。
- 生产入口改成一个静态工厂（例如 `RobotContainer.create(mode, configs...)`），内部按运行模式调用各模块的 Assembly，再调用上面的构造器。
- `RobotContainerTest` 用替身 IO 建好各模块，直接调用同一个构造器。
- 影响范围是 `RobotContainer.java`、`Robot.java` 的调用处和 `RobotContainerTest`。

## 7. 道具可视化与位姿状态的统一（2026-12-15 用户建议）

现状（`main` `757df5a` 加上本分支 r5 的改动）：

| 类 | 位置 | 做什么 | 读取方 |
| --- | --- | --- | --- |
| `RobotState`（r2 到 r5 使用的名字） | `frc.robot` 根包 | 接收 `Drive` 发布的快照，提供位姿、速度、健康状态和预测，记录 `RobotState/*` | 底盘命令、绑定、自动工厂、灯效 |
| `GamePieceVisualizer` | `visualization/` | 接收位姿供应者和道具来源，把挂点局部道具变换到场地坐标，发布 `GamePieces/<key>` | 没有代码读取，只有 AdvantageScope 显示 |
| `RobotVisualizer` | `visualization/` | 把电梯高度组装成 9 项组件位姿，发布 `Robot/Components` | 没有代码读取，只有 AdvantageScope 显示 |

- 位姿状态和道具可视化的共同点：都由容器创建，都不是机构，都每周期更新一次并发布日志，都依赖当前位姿或机构状态。
- 不同点：位姿状态有读取接口，消费方在代码里读；`GamePieceVisualizer` 只有日志输出，没有读取接口，位姿通过供应者注入，而不是从状态类读取。
- `RobotVisualizer` 只做显示用的几何组装，没有被读取的需求，不属于状态。

结论：位姿状态和道具状态放进同一个包 `robotstate/`，统一成 `PoseState` 和 `GamePieceState`；`RobotVisualizer` 留在 `visualization/`。

254 的 `RobotState` 是一个类，用一组设置和读取方法保存位姿、速度、电梯高度、手腕角度等全部状态（`RobotState.java` 第 363–419 行，例如 `setElevatorHeightMeters`、`getElevatorHeightMeters`）。本项目改为按状态拆成多个类，放在同一个包里，消费方只依赖它需要的状态类。
