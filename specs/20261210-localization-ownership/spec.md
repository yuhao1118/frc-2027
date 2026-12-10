# Localization 装配归属 Lite Spec

日期：2026-12-10；Revision：r1；状态：complete。
用户确认：r1 已确认（2026-12-10，「可以，你可以修改 test 以适配新的架构。可以加中性的 DrivetrainObservation。在新的 worktree 实现」）；提交并本地合入 `main`、清理 worktree 已确认（2026-12-10，「提交一版本，合入 main，清理 worktree」）；关联 spec：无。

> **方案结论**：`Localization` 改由 `RobotContainer` 创建，注入 `Drive` 与 `Vision`。`Drive` 读取输入时调用 `localization.addDrivetrainObservation(...)`，`Vision` 读取输入时调用 `localization.addVisionObservation(...)`，融合全部在 `Localization` 内完成。`Drive` 不再创建定位器，也不再暂存和排序视觉观测。融合算法、日志字段和每周期的输入顺序不变。

## 1. 需求与边界

**问题。** 定位现在挂在底盘名下，体现在四处：

| 现状 | 位置 |
| --- | --- |
| `Drive` 构造时自己创建定位器：`localization = new Localization(config, clock, fusion)` | [Drive.java](../../src/main/java/frc/robot/subsystems/drive/Drive.java) 第 77 行 |
| 视觉观测先进入 `Drive` 的 `pendingVision` 队列，`Vision` 的接收方接的是 `drive::queueVisionObservation` | [RobotContainer.java](../../src/main/java/frc/robot/RobotContainer.java) 第 88 行、[VisionAssembly.java](../../src/main/java/frc/robot/subsystems/vision/VisionAssembly.java) 第 29 行 |
| `Drive.updateLocalization()` 负责排序观测并逐帧调用 `localization.observe(...)` | [Drive.java](../../src/main/java/frc/robot/subsystems/drive/Drive.java) 第 104–120 行 |
| `Localization.update(DriveIOInputs inputs)` 直接读取底盘 IO 的完整输入对象 | [Localization.java](../../src/main/java/frc/robot/localization/Localization.java) 第 5–6、79 行 |

**目标。**

1. `RobotContainer` 创建 `Localization`，传给需要它的机构。
2. `Drive` 与 `Vision` 各自调用 `Localization` 的 `addDrivetrainObservation` / `addVisionObservation` 送入观测，融合在 `Localization` 内完成。

**不做的事。**

- 不改融合算法：阈值、历史缓冲、播种条件和预测保持原样。
- 不改日志字段：`Localization/*`、`Drive/*`、`Vision/*` 的键和含义不变。
- 不改读取入口：命令继续通过 `drive.getPose()`、`drive.localization()`、`drive.resetPose()` 使用定位。

## 2. 现状与方案

### 2.1 现状

每个周期的输入与定位现在这样执行（[RobotContainer.java](../../src/main/java/frc/robot/RobotContainer.java) 第 145–152 行）：

```java
drive.readInputs();        // 读输入并记录
vision.updateInputs();     // 合格观测进入 drive.pendingVision
lights.readInputs();
drive.updateLocalization();  // 先 update(里程计)，再融合排队的视觉观测，最后做健康停车
```

### 2.2 调研

三个强队都把定位状态放在底盘之外，由容器创建；差异在于谁负责送入观测。

| 项目 | 做法 | 采纳结论 |
| --- | --- | --- |
| 254（2025，`ae1aa58`） | [RobotContainer.java](https://github.com/Team254/FRC-2025-Public/blob/ae1aa582b1cadb8462e6cb90718880d11a8f42b1/src/main/java/com/team254/frc2025/RobotContainer.java#L235) 第 235 行 `new RobotState(visionEstimateConsumer)`；底盘 IO 在 `DriveIOHardware.java` 第 113 行调用 `addOdometryMeasurement(timestamp, pose)` | 采纳“容器创建、底盘与视觉各自送入”。不采纳在 IO 层算好位姿再送入：本项目送原始轮组批次，回放时才能重算融合 |
| 2910（2026，`921c85b`） | [RobotContainer.java](https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/RobotContainer.java#L66) 第 66 行 `new RobotState()`；`RobotState.java` 第 30–69 行提供 `addPoseObservation`、`addOdometryMeasurement`、`addVisionObservation`，由底盘 IO 与视觉子系统直接调用 | 采纳接口形态：送入方直接调用定位器的 `add*` 方法。送入点放在 `Drive` 而不是 IO，与本项目“IO 只取数”的划分一致 |
| 1678（2026，`0f403dd`） | `CameraSubsystem.java` 第 86 行调用 `Drive.mInstance.addVisionUpdate(...)`，再由 `Drive.java` 第 411 行转发给底盘 drivetrain 的 `addVisionMeasurement` | 与本项目现状相同，不采纳 |

### 2.3 方案

**装配。** `RobotContainer` 先创建定位器，再把它交给底盘和视觉。

```java
this.localization = new Localization(driveConfig, now(), RobotState::isDisabled);
var driveBuilt = DriveAssembly.create(mode, driveConfig, localization);
this.drive = driveBuilt.drive();
this.vision = VisionAssembly.create(mode, visionConfig, field, driveBuilt.io(), localization, now());
lights.installPersistent(this::alliance, localization::healthy, localization::precise);
```

**Localization 接口。** 两个送入方法取代原来的 `update` 和 `observe`。输入是两个观测类型，分别定义在产生它们的机构包内：新增的 `DrivetrainObservation` 放在 `drive`，原有的 `VisionObservation` 从 `localization` 移到 `vision`。`Localization` 不再读取底盘 IO 的完整输入对象。

```java
// 新增 subsystems/drive/DrivetrainObservation.java：底盘机构交给定位器的轮组批次。
public record DrivetrainObservation(
    boolean connected,
    boolean odometryValid,
    boolean deviceReset,
    double[] sampleTimestamps,
    double[] sampleYawRadians,
    double[] sampleDistancesMeters,
    double[] sampleAnglesRadians,
    boolean[] sampleValid,
    ChassisVelocities velocity) {}

// Localization
public Localization(DriveConfig config, DoubleSupplier clock, BooleanSupplier disabled);
public void addDrivetrainObservation(DrivetrainObservation observation);   // 原 update(DriveIOInputs)
public String addVisionObservation(VisionObservation observation);          // 原 observe(observation, disabled)
```

- `DrivetrainObservation` 的九项就是现在 `update` 实际读取的字段，其余底盘输入仍只属于 `Drive`。
- 机器人是否禁用从 `observe` 的参数改为构造时注入的供应者，只在首次多标签播种时使用。
- `FusionParameters` 仍可经另一个构造传入，供测试调参。

**Drive。** 读取输入时直接送出轮组批次；健康停车从原 `updateLocalization()` 中独立成一个方法。

```java
public void readInputs() {
  io.updateInputs(inputs);
  Logger.processInputs("Drive/State", inputs);
  localization.addDrivetrainObservation(drivetrainObservation());
}

/** 每周期输入与定位更新后调用：禁用或定位不健康时停止输出。 */
public void stopIfUnhealthy() {
  fault.set(!localization.healthy());
  if (disabled.getAsBoolean() || !localization.healthy()) {
    stop();
  }
  Logger.recordOutput("Drive/Healthy", localization.healthy());
}
```

`pendingVision` 字段、`queueVisionObservation()` 和 `updateLocalization()` 删除。`resetPose()` 保留，去掉清空视觉队列的那一行。

`Drive` 的六参构造（`controlPeriod` 加 `FusionParameters`）目前没有调用方。`FusionParameters` 改由 `Localization` 的构造接收，这个构造随 `Drive` 构造签名的调整一并删除。`Drive` 与 `DriveAssembly` 不再接收时钟参数：时钟只有定位器使用，随 `Localization` 的创建移到容器。

**Vision。** 构造参数从 `Consumer<VisionObservation>` 改为 `Localization`，合格帧在 `updateInputs()` 里直接送入。

```java
localization.addVisionObservation(new VisionObservation(...));   // 原 consumer.accept(...)
```

**周期顺序。**

| 顺序 | 现在 | 改后 |
| --- | --- | --- |
| 1 | `drive.readInputs()` | `drive.readInputs()`：读输入、记录、送出轮组批次 |
| 2 | `vision.updateInputs()` | `vision.updateInputs()`：读帧、筛选、送出视觉观测 |
| 3 | `lights.readInputs()` | `lights.readInputs()` |
| 4 | `drive.updateLocalization()` | `drive.stopIfUnhealthy()`：告警与停车 |

“同一周期先送里程计、再送视觉”这条规则不变。现在靠 `Drive` 的队列保证，改后靠 `beforeScheduler()` 的调用顺序保证。`drive.readInputs()` 一直在 `vision.updateInputs()` 之前，实车、仿真和回放的融合结果因此不变。

**测试随接口调整。**

| 测试 | 调整 |
| --- | --- |
| `LocalizationTest` | `update(in)` 改为先构造 `DrivetrainObservation` 再送入；`observe(a, false)` 改为 `addVisionObservation(a)`；新增一条用例，验证多标签观测只在禁用时播种 |
| `VisionTest` | `Vision` 接入真实 `Localization`，断言从“交付了哪些观测对象”改为定位结果的位姿、航向和质量；删除“模块注册顺序”用例，因为 `Drive` 与 `Vision` 已不互相依赖；新增一条用例，验证 CONSTRAINED 帧只融合平移 |
| `FrameObservationTest` | 用到 `Vision` 的一条用例改为与参考定位器对照：等时刻的两台相机帧各送入一次 |
| `RobotContainerTest` | 测试用容器构造函数增加 `Localization` 参数 |
| `DriveAssistTest`、`FollowTrajectoryTest` | `Drive` 构造改为传入 `Localization`，每周期调用改为 `readInputs()` 加 `stopIfUnhealthy()` |

**影响范围。** Java 接口的变化限于 `Localization`、`Drive`、`Vision` 的构造与方法签名。日志回放、运行模式与设备边界不变，所以按 Lite 处理。

| ID | 要改变的行为 | 可判定的验收标准 |
| --- | --- | --- |
| FR-001 | `Localization` 由 `RobotContainer` 创建并注入 `Drive`、`Vision` | `src/main/java` 中 `new Localization(` 只出现在 `RobotContainer.java` |
| FR-002 | `Drive`、`Vision` 直接向 `Localization` 送入观测，`Drive` 不再缓存或排序视觉观测 | `Drive.java` 中不再有 `pendingVision` 和 `queueVisionObservation`；`Drive.readInputs()` 调用 `addDrivetrainObservation`，`Vision.updateInputs()` 调用 `addVisionObservation` |
| FR-003 | `Localization` 只读取两个机构各自定义的观测类型，不再读取底盘 IO 的完整输入对象 | `Localization.java` 不再引用 `DriveIO`；`DrivetrainObservation` 在 `subsystems/drive/`，`VisionObservation` 在 `subsystems/vision/` |
| FR-004 | 定位结果与日志字段不变 | 用改动前录的源日志回放，`Localization/*` 各字段与源日志逐样本一致 |
| FR-005 | 禁用或定位不健康时仍停止底盘输出 | `RobotContainerTest` 的断连停车用例通过；仿真中禁用后 `Drive/Request` 为 `Idle` |
| FR-006 | 文档与规则同步 | 活动文档中不再出现 `drive.updateLocalization`、`queueVisionObservation` 和“`Drive` 持有 `Localization`”的描述 |

## 3. 实施与验证

按 [任务清单](tasks.md) 实施，按 [测试计划](test-plan.md) 验证。实施前先在未改代码的任务分支录一份含视觉的仿真日志，作为回放对照的源日志。

验证在本机 macOS 进行；实车、Windows 和 Linux 不在本次范围。

## 4. 修订记录

| Revision | 改变了什么 | 更新了哪些文档 | 用户确认 |
| --- | --- | --- | --- |
| r1 | 初版 | spec、tasks、test-plan | 已确认（2026-12-10） |

实施中按用户意见调整了观测类型的位置，目标与范围不变，未提升 revision。用户原话：「要不就都不加中立的 observation 直接读 input。要不都加，但是定义在 subsystem 各自模块内」。采用后一种：两个观测类型都保留，`DrivetrainObservation` 定义在 `drive`，`VisionObservation` 移到 `vision`。没有采用“直接读输入”，因为视觉侧要让 `Localization` 读取带 PhotonVision 解算器的 `FrameObservation`，并另外传入相机名。

## 5. 最终结果

已提交并本地合入 `main`，未推送；任务 worktree 与分支已清理。基线 `ad37a76`。

**最终行为**

- `RobotContainer` 创建 `Localization`，经 `DriveAssembly`、`VisionAssembly` 注入 `Drive` 与 `Vision`。
- `Drive.readInputs()` 记录输入后调用 `addDrivetrainObservation`；`Vision.updateInputs()` 筛出合格帧后调用 `addVisionObservation`；`beforeScheduler()` 末尾由 `drive.stopIfUnhealthy()` 告警和停车。
- `DrivetrainObservation` 定义在 `subsystems/drive/`，`VisionObservation` 定义在 `subsystems/vision/`。
- `Drive` 不再接收时钟，也不再有 `pendingVision`、`queueVisionObservation()`、`updateLocalization()` 和六参构造。

**验证（macOS）**

| 项目 | 结果 |
| --- | --- |
| 普通测试 | `./gradlew spotlessApply build` 通过，98 项测试，失败、错误和跳过均为 0 |
| 代码检查 | FR-001、FR-002、FR-003、FR-006 的命令结果均符合预期 |
| 回放对照 | 用改动前代码录制的仿真日志执行 `AKIT_LOG_PATH=<源日志> ./gradlew run`，共三次。79 对输出中，`Localization/` 下 9 个字段全部逐样本一致。有分歧的只有 `Console`，以及 `Scheduler/Events` 的 JSON 键顺序（内容相同，键顺序随 JVM 实例变化） |
| 仿真 | 改动后代码运行同一段仿真：`Localization/Quality` 在 0.15 s 后变为 `VISION` 并保持 16.8 s；`FusedPose` 中位数 (2.00009, 1.99995)，`Simulation/GroundTruth` 为 (2, 2)；`Drive/Healthy` 始终为 `true` |

仿真输入由项目外的临时入口用官方 `DriverStationSim` 注入：禁用 5 秒、遥控使能 10 秒、再禁用 2 秒。机器人静止，没有手柄输入，所以 `Drive/Request` 全程为 `Idle`。源日志、回放日志和比较结果保存在 `.trae/evidence/localization-ownership/`。

**未验证**

- 由官方 DS 驱动的交互仿真，以及带手柄输入的行驶。
- AdvantageScope 截图没有完成：操作期间另有 AdvantageScope 实例在运行，桌面工具无法指定目标窗口。
- 实车、Windows 和 Linux。
