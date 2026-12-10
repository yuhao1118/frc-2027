# 实施计划

## 技术设计

### 职责与线程

- `Drive` 在主线程持有 `DrivePoseEstimator`。更新里程计、融合视觉、重置和查询都在主线程完成，与现状相同。
- `Vision` 在 `updateInputs()` 里调用 `drive.addVisionObservation`。这一步排在 `drive.readInputs()` 之后，估计器里已有本周期的轮组批次。
- 后台线程的分工不变：Phoenix DAQ 回调只复制缓存入队，SIM 的 Notifier 只推进官方物理。

### 估计器的输入

`DrivePoseEstimator.update(DriveIOInputs)` 取代 `Localization.addDrivetrainObservation(DrivetrainObservation)`，读取的还是同样九个字段，所以 `DrivetrainObservation` 不再需要。

改前，[Localization.java](../../src/main/java/frc/robot/localization/Localization.java) 第 93–95 行：

```java
public void addDrivetrainObservation(DrivetrainObservation observation) {
  velocity = observation.velocity();
  healthy = observation.connected() && observation.odometryValid() && !observation.deviceReset();
```

改后：

```java
void update(DriveIOInputs inputs) {
  velocity = inputs.velocity;
  healthy = inputs.connected && inputs.odometryValid && !inputs.deviceReset;
```

其余方法原样迁移：`addVisionObservation`、`reset`、`current`、`healthy`、`precise`、`samplePose`、`sampleHeading`、`predict` 和日志输出。

### Drive 的接口

`Drive.java` 中与位姿有关的部分，改后如下：

```java
private final DrivePoseEstimator poseEstimator;

public Drive(DriveIO io, DriveConfig config, BooleanSupplier disabled, DoubleSupplier clock) {
  // …
  this.poseEstimator = new DrivePoseEstimator(config, clock, disabled);
}

public void readInputs() {
  io.updateInputs(inputs);
  Logger.processInputs("Drive/State", inputs);
  // 先更新里程计，本周期随后的视觉融合才能取到历史位姿。
  poseEstimator.update(inputs);
}

public Pose2d getPose() {
  return poseEstimator.current().pose();
}

public ChassisVelocities getVelocity() {
  return poseEstimator.current().velocity();
}

/** 视觉合格帧由此融合进底盘位姿估计器，返回接受结果或拒绝原因。 */
public String addVisionObservation(VisionObservation observation) {
  return poseEstimator.addVisionObservation(observation);
}

/** 曝光时刻的历史航向，供视觉的单标签辅助解算使用。 */
public Optional<Rotation2d> sampleHeading(double timestamp) {
  return poseEstimator.sampleHeading(timestamp);
}

/** 位姿估计可用：设备已连接，轮组采样新鲜且有效。 */
public boolean poseHealthy() {
  return poseEstimator.healthy();
}

/** 位姿估计精确：可用，并且已经播种或半秒内融合过视觉。 */
public boolean posePrecise() {
  return poseEstimator.precise();
}

public void resetPose(Pose2d pose) {
  poseEstimator.reset(pose);
  reseed = true;
  Logger.recordOutput("Drive/PoseReset", pose);
}
```

`Drive` 内部原来调用 `localization.healthy()` 的地方（`stopIfUnhealthy`、`runVelocity`、`stopWithX`、`characterize`）改用 `poseHealthy()`。

### 视觉与装配

改后：

```java
// Vision.java：构造函数的第三个参数由 Localization 改为 Drive
drive.addVisionObservation(new VisionObservation(...));

// VisionAssembly.java：接收 Drive，把历史航向的查询交给视觉 IO
public static Vision create(
    Mode mode,
    VisionConfig config,
    Field field,
    DriveIO driveIO,
    Drive drive,
    DoubleSupplier clock) {
  return new Vision(ioFor(mode, config, field, driveIO, drive), field, drive, clock);
}

DoubleFunction<Optional<Rotation2d>> heading = drive::sampleHeading;

// RobotContainer.java：实车装配
var driveBuilt = DriveAssembly.create(mode, driveConfig, now());
this.drive = driveBuilt.drive();
this.vision =
    VisionAssembly.create(mode, visionConfig, field, driveBuilt.io(), drive, now());
lights.installPersistent(this::alliance, drive::poseHealthy, drive::posePrecise);

// RobotContainer.java：测试用构造函数去掉 Localization 参数
public RobotContainer(
    Drive drive, DriverControls controls, VisionIO visionIO, Field field, Elevator elevator)
```

`DriveAssembly.create(mode, config, clock)` 内部改为 `new Drive(io, config, RobotState::isDisabled, clock)`。

### 目录

```text
src/main/java/frc/robot/
├── RobotContainer.java                只装配：先建 Drive，再把它交给 Vision 和灯效
└── subsystems/
    ├── drive/
    │   ├── Drive.java                 位姿唯一来源，同时负责轮组控制
    │   ├── DrivePoseEstimator.java    新增，包内私有：原 Localization 的算法
    │   ├── DriveAssembly.java         create(mode, config, clock)
    │   ├── DrivetrainObservation.java 删除
    │   └── …
    └── vision/
        ├── Vision.java                合格帧调用 drive.addVisionObservation
        ├── VisionAssembly.java        接收 Drive，把 drive::sampleHeading 交给视觉 IO
        ├── VisionObservation.java     不变，仍定义在产生观测的 vision 包
        └── …

src/main/java/frc/robot/localization/   整个目录删除
```

对象之间的依赖只有一个方向：`Vision` 持有 `Drive`，`Drive` 不持有 `Vision`。`Drive.addVisionObservation` 的签名引用 `VisionObservation`。

### 日志键

| 现在 | 改后 |
| --- | --- |
| `Localization/FusedPose` | `Drive/FusedPose` |
| `Localization/OdometryOnly` | `Drive/OdometryOnly` |
| `Localization/Quality` | `Drive/Quality` |
| `Localization/FusionParameters` | `Drive/FusionParameters` |
| `Localization/RejectedSamples` | `Drive/RejectedSamples` |
| `Localization/AcceptedVision` | `Drive/AcceptedVision` |
| `Localization/PredictedPose`、`PredictionHorizonSeconds`、`PredictionInputAgeSeconds` | `Drive/` 下的同名键 |
| `Localization/Vision/<相机>/Decision` | `Drive/Vision/<相机>/Decision` |

### 测试调整

| 测试 | 调整 |
| --- | --- |
| `LocalizationTest` | 移到 `subsystems/drive/DrivePoseEstimatorTest.java`，五个用例保留。构造 `DrivetrainObservation` 改为直接给 `DriveIOInputs` 的九个字段赋值，调用 `update(inputs)` |
| `VisionTest` | 改用 `new Drive(io)` 和 `new Vision(camera, field, drive)`。质量断言改为位姿保持原点、`drive.poseHealthy()` 为真 |
| `FrameObservationTest` | 参考和实测各建一个 `Drive`。参考直接调用 `addVisionObservation`，实测经 `Vision` 送帧，比较两者的 `getPose()` |
| `RobotContainerTest` | 容器构造去掉 `Localization` 参数，底盘改用 `new Drive(io)` |
| `DriveAssistTest`、`FollowTrajectoryTest` | 改为 `new Drive(io, DriveConfig.combatA(), () -> false, Timer::getTimestamp)` |

### 文档同步

| 文件 | 改动 |
| --- | --- |
| `AGENTS.md`（根） | 目录树去掉 `localization/`。周期说明和硬约束改为“位姿只读 `Drive`”。任务导航去掉定位规则的链接 |
| `ARCHITECTURE.md` | 数据流图的定位节点、主循环第 2 行、线程与所有权的两段 |
| `README.md` | 目录清单 |
| `subsystems/AGENTS.md` | 周期与运行模式中关于定位的两条 |
| `subsystems/drive/AGENTS.md` | 并入原定位规则中的融合、reset 和验证条目 |
| `subsystems/vision/AGENTS.md` | 融合位置改为 `Drive` |
| `localization/AGENTS.md` | 删除 |
| `docs/guidance/localization-walkthrough.md` | 按新分工改写：位姿来源、代码组织表、里程计更新、视觉融合、播种与重置、查询接口、健康与质量 |
| `docs/reference/` 下的 `logging.md`、`verification-scenarios.md`、`coordinates-config.md`、`commands-v3-architecture.md`、`spec-full-template.md` | 字段路径和措辞 |
| `docs/guidance/` 下的 `tuning.md`、`development.md`、`workspace-setup.md`、`ctre-integration.md` | 字段路径和措辞 |
| `dashboards/advantagescope/` 下的 `drive.json`、`vision.json`、`auto.json`、`README.md` | 机器人位姿和纯里程计的字段绑定 |
| `.agents/skills/frc-debug/SKILL.md`、`scripts/wpilog_query.py` | 字段名示例 |

历史 spec 保留当时的记录，不修改。

### 实施顺序

1. 新建 `DrivePoseEstimator`，迁移算法，移动并调整它的单元测试。
2. 改 `Drive` 的接口。
3. 改 `Vision`、`VisionAssembly`。
4. 改 `DriveAssembly`、`RobotContainer`、`Lights` 的参数名。
5. 改四个命令和其余测试。
6. 删除 `localization/` 目录和 `DrivetrainObservation`，更新 AdvantageScope 布局。
7. 同步文档。
8. 按测试计划验证。

### 风险

- 与 `fix/auto-trajectory-jerk` 的重叠见 spec 第 5 节。
- 日志键改名后，`wpilog_query.py replay-compare` 按字段名配对，不能直接对照新旧日志。回放对照改为用 `values` 分别导出两份日志的字段再比较。

## 改动对应

| 需求 | 涉及文件或行为 | 实施方式 | 验证 |
| --- | --- | --- | --- |
| FR-001 | `DrivePoseEstimator.java`、`Drive.java`、`DrivetrainObservation.java` | 算法原样迁入包内私有的估计器，由 `Drive` 创建；`Drive` 提供 `getPose`、`addVisionObservation`、`poseHealthy` 等接口 | test-plan 第 1、2 节 |
| FR-002 | `Vision.java`、`VisionAssembly.java` | 接收 `Drive`，合格帧调用 `drive.addVisionObservation` | test-plan 第 1、2 节 |
| FR-003 | `RobotContainer.java`、`DriveAssembly.java`、`Lights.java` | 容器先建 `Drive`，再装配 `Vision` 和灯效 | test-plan 第 1、2 节 |
| FR-004 | 估计器的算法 | 原样迁移，只换输入来源和日志键 | test-plan 第 3 节 |
| FR-005 | `WheelRadiusCalibration`、`DriveWithHeading`、`DriveToPose`、`CharacterizeDrive` | 健康状态改用 `drive.poseHealthy()`、`drive.posePrecise()` | test-plan 第 2、4 节 |
| FR-006 | `localization/` 目录、`dashboards/advantagescope/*.json` | 删除目录，日志键改为 `Drive/*`，布局文件同步 | test-plan 第 1、4 节 |
| FR-007 | 文档同步表中的文件 | 按 `Drive` 持有位姿改写 | test-plan 第 1 节 |
