# 实施计划

## 技术设计

### 职责与线程

- `robotstate/`：全局状态类。`PoseState` 保存 `Drive` 发布的最新快照，提供读取和预测；`GamePieceState` 保存各来源道具在场地坐标下的位姿；`RobotComponentState` 保存按电梯高度组装的 9 项机器人组件位姿。三个类都是普通类，不是 Mechanism，不占用资源，不进调度器，只在主线程访问，不读硬件。
- `Drive`（`subsystems/drive/`）：继续创建并持有 `DrivePoseEstimator`，只负责融合、重置、视觉融合入口和历史航向查询。公开方法 `publishState()` 是 `PoseState` 唯一的写入来源。
- `RobotContainer`：生产入口 `create` 创建 `PoseState`，按运行模式调用各模块的 Assembly；唯一的构造器接收装配好的模块，连接依赖并安装绑定，同时创建 `GamePieceState` 和 `RobotComponentState`；每周期在视觉融合完成后调用一次 `drive.publishState()`，在输出阶段末端依次调用 `robotComponentState.update()` 和 `gamePieceState.update()`。
- 后台线程的分工不变：Phoenix DAQ 回调只复制缓存入队，SIM 的 Notifier 只推进官方物理。

### 状态类的统一风格

| 方面 | 约定 | `PoseState` | `GamePieceState` |
| --- | --- | --- | --- |
| 命名 | 类名 `XxxState`；发布方法 `accept(快照)` 或 `update()`；读取方法 `get...()`、`is...()` | `accept(DriveStateSnapshot)`、`getPose()`、`healthy()` | `update()`、`getPieces(key)` |
| 构造 | 只接收依赖 | `PoseState(DoubleSupplier clock)` | `GamePieceState(PoseState poseState, List<Source> sources)` |
| 发布 | 一个方法，每周期调用一次 | `Drive.publishState()` 内部调用 `accept`，每周期一次；`resetPose()` 之后立即再调用一次 | 容器在输出阶段末端调用 `update()`，从 `PoseState` 取当前位姿 |
| 读取 | 返回最新一份的值或不可变副本 | `getPose()`、`getRotation()`、`getVelocity()`、`healthy()`、`precise()` | `getPieces(key)` 返回不可变列表 |
| 日志 | 发布时记录在 `RobotState/<状态名>/` 下 | `RobotState/Pose/*` | `RobotState/GamePieces/<key>` |
| 日志（`RobotComponentState`） | 同上 | `RobotState/RobotComponents` | — |
| 快照 | 快照类型定义在生产方的包里 | `DriveStateSnapshot` 在 `subsystems/drive/` | 来源 `Source` 是 `GamePieceState` 的内嵌记录 |

规则写在 [robotstate/AGENTS.md](../../src/main/java/frc/robot/robotstate/AGENTS.md)，其中包含新增一个状态的步骤。

### PoseState

```java
// robotstate/PoseState.java
public PoseState(DoubleSupplier clock);
public void accept(DriveStateSnapshot snapshot);
public Pose2d getPose();
public Rotation2d getRotation();
public ChassisVelocities getVelocity();
public boolean healthy();
public boolean precise();
public Optional<Pose2d> predict(double horizon);
```

- 尚未收到快照时，保存的是一份初始快照：位姿与纯里程计位姿为 `Pose2d.ZERO`、速度为零、不可用、不精确、质量为 `UNAVAILABLE`，时间戳为负无穷。读数与改动前 `Drive` 在首次读输入之前一致，预测因为输入年龄无穷大而返回空。
- `accept` 保存最新快照，并记录位姿的状态日志，每周期一条：

```java
public void accept(DriveStateSnapshot snapshot) {
  latest = snapshot;
  Logger.recordOutput("RobotState/Pose/FusedPose", snapshot.pose());
  Logger.recordOutput("RobotState/Pose/OdometryOnly", snapshot.odometryPose());
  Logger.recordOutput("RobotState/Pose/Quality", snapshot.quality().name());
  Logger.recordOutput("RobotState/Pose/Healthy", snapshot.healthy());
}
```

- 融合过程的诊断留在 `DrivePoseEstimator.log()`：`Drive/FusionParameters`、`Drive/RejectedSamples`、`Drive/AcceptedVision`，以及逐帧的 `Drive/Vision/<相机>/Decision`。`Drive.stopIfUnhealthy()` 不再记录 `Drive/Healthy`。
- `accept` 只保存最新快照。多帧历史的实现方式，在有使用方并确定是否需要插值查询后再定；本次不对外提供历史查询。
- `predict` 的算法来自 `DrivePoseEstimator.predict`：恒定速度的 SE(2) 积分，结果不写回任何估计。时间定义按已确认的决定：返回“当前时刻 + 前瞻时间”的位姿。

```java
Optional<Pose2d> predict(double horizon) {
  double age = clock.getAsDouble() - latest.timestamp();
  if (!latest.healthy() || horizon < 0 || horizon > MAX_PREDICTION_SECONDS
      || age > MAX_INPUT_AGE_SECONDS) {
    return Optional.empty();
  }
  // 从最新采样时刻外推到“当前时刻 + 前瞻时间”，输入年龄计入外推时间。
  double time = age + horizon;
  var velocity = latest.velocity();
  var twist = new Twist2d(
      velocity.vx * time, velocity.vy * time, velocity.omega * time);
  var predicted = latest.pose().plus(twist.exp());
  Logger.recordOutput("RobotState/Pose/PredictedPose", predicted);
  Logger.recordOutput("RobotState/Pose/PredictionHorizonSeconds", horizon);
  Logger.recordOutput("RobotState/Pose/PredictionInputAgeSeconds", age);
  return Optional.of(predicted);
}
```

- 同一个周期里用不同前瞻时间多次调用 `predict`，`RobotState/Pose/PredictedPose` 会在一个周期内记录多个值。目前没有生产调用方；接入使用方时如果需要同时记录多个前瞻，再按前瞻分开键名。

### GamePieceState

```java
// robotstate/GamePieceState.java
public record Source(
    String key, Supplier<Pose3d> robotRelativeAnchor, Supplier<Pose3d[]> localPieces) {}

public GamePieceState(PoseState poseState, List<Source> sources);
public void update();
public List<Pose3d> getPieces(String key);
```

```java
public void update() {
  if (sources.isEmpty()) {
    return;
  }
  fieldPieces.clear();
  for (var entry : computeFieldPieces().entrySet()) {
    var pieces = entry.getValue().toArray(new Pose3d[0]);
    fieldPieces.put(entry.getKey(), List.of(pieces));
    Logger.recordOutput("RobotState/GamePieces/" + entry.getKey(), pieces);
  }
}

public List<Pose3d> getPieces(String key) {
  return fieldPieces.getOrDefault(key, List.of());
}
```

- `computeFieldPieces()` 是原来的坐标变换，公式和实现不变：`fieldPiece = fieldRobot × robotAnchor × localPiece`，`fieldRobot` 取自 `PoseState.getPose()`。
- 与原来的 `GamePieceVisualizer` 相比，变化是：位姿从 `PoseState` 读取，不再接收位姿供应者；变换结果保存下来，可以通过 `getPieces(key)` 读取；日志键从 `GamePieces/<key>` 改为 `RobotState/GamePieces/<key>`。
- 没有来源时没有输出；已注册的 key 即使没有道具，也逐周期发布空数组清除残留。这两条行为不变。

### RobotComponentState

```java
// robotstate/RobotComponentState.java
public RobotComponentState(DoubleSupplier elevatorHeightMeters);
public void update();
public Pose3d[] getComponents();
```

```java
public void update() {
  // 只读本周期已 processInputs 的电梯高度快照，不读 goal、不读 NT 计算值。
  components = computeComponents(elevatorHeightMeters.getAsDouble());
  Logger.recordOutput("RobotState/RobotComponents", components);
}

public Pose3d[] getComponents() {
  return components.clone();
}
```

- `computeComponents(h)` 是原来的组装函数，装配关系和坐标不变。
- 与原来的 `RobotVisualizer` 相比，变化是：依赖从 `Elevator` 改为电梯高度的供应者；组装结果保存下来，可以通过 `getComponents()` 读取；日志键从 `Robot/Components` 改为 `RobotState/RobotComponents`。
- 尚未更新时按电梯高度 0 组装。

### 发布内容与时机

`DriveStateSnapshot` 定义在 `subsystems/drive/`：

```java
// subsystems/drive/DriveStateSnapshot.java：底盘交给 PoseState 的一份估计状态。
public record DriveStateSnapshot(
    Pose2d pose,
    ChassisVelocities velocity,
    double timestamp,
    boolean healthy,
    boolean precise,
    Pose2d odometryPose,
    Quality quality) {
  public enum Quality { UNAVAILABLE, ODOMETRY, SEEDED, VISION }
}
```

每周期一次的发布由容器在输入阶段末尾触发。[RobotContainer.java](../../src/main/java/frc/robot/RobotContainer.java)：

```java
drive.readInputs();
vision.updateInputs();
// 本周期的里程计和视觉融合都已完成，发布一次状态；调度和输出阶段读到的都是这一份。
drive.publishState();
lights.readInputs();
drive.stopIfUnhealthy();
```

[Drive.java](../../src/main/java/frc/robot/subsystems/drive/Drive.java) 中与发布有关的部分：

```java
public void readInputs() {
  io.updateInputs(inputs);
  Logger.processInputs("Drive/State", inputs);
  // 先更新里程计；本周期随后的视觉融合要按曝光时刻取历史位姿。
  poseEstimator.update(inputs);
}

/** 视觉合格帧由此融合进底盘位姿估计器，返回接受结果或拒绝原因。 */
public String addVisionObservation(VisionObservation observation) {
  return poseEstimator.addVisionObservation(observation);
}

/** 每周期输入阶段末尾调用一次；重置位姿时 resetPose 会立即再发布一次。 */
public void publishState() {
  var current = poseEstimator.current();
  poseState.accept(
      new DriveStateSnapshot(
          current.pose(),
          current.velocity(),
          current.timestamp(),
          poseEstimator.healthy(),
          poseEstimator.precise(),
          poseEstimator.odometryPose(),
          current.quality()));
}

public void resetPose(Pose2d pose) {
  poseEstimator.reset(pose);
  io.resetPose(pose);
  reseed = true;
  publishState();
  Logger.recordOutput("Drive/PoseReset", pose);
}
```

`readInputs()` 和 `addVisionObservation()` 不发布。这样 `PoseState` 一个周期只更新一次，读到的一定是本周期融合完成后的状态。`resetPose()` 在调度阶段被命令调用，同一周期随后的命令要读到重置后的位姿，所以立即发布。

### Drive 的接口

| 方法 | 改前 | 改后 |
| --- | --- | --- |
| `Drive(DriveIO io)` | 单参构造，只有测试使用 | 删除；测试显式创建 `PoseState` 并使用完整构造 |
| `Drive(io, config, disabled, clock)` | 四参构造 | 增加 `PoseState` 参数 |
| `getPose`、`getRotation` | public | 删除 |
| `getVelocity` | public | private，只供 `seedGenerator` 使用 |
| `poseHealthy` | public | private，只供 `runVelocity`、`stopWithX`、`characterize`、`stopIfUnhealthy` 使用 |
| `posePrecise` | public | 删除 |
| `resetPose`、`addVisionObservation`、`sampleHeading`、`rawHeading` | public | 不变 |
| `publishState` | 无 | public，由容器每周期调用一次，`resetPose` 内部也调用 |

### RobotContainer 的构造

改动前有两个构造器，装配之后的连接语句各写了一遍。改后只保留一个构造器，生产入口改为静态工厂：

```java
// RobotContainer.java
/** 已装配的模块：生产由各模块的 Assembly 按运行模式创建，测试用替身 IO 创建。 */
public record Modules(
    Drive drive, DriverControls controls, Vision vision, Field field,
    Elevator elevator, Lights lights) {}

/** 唯一的构造器：连接各模块的依赖，安装常驻灯效、绑定与自动工厂。 */
public RobotContainer(PoseState poseState, Modules modules) {
  // 赋值各模块字段之后：
  this.superstructure = new Superstructure(elevator);
  this.robotComponentState = new RobotComponentState(elevator::positionMeters);
  // 机构道具来源在此装配。
  this.gamePieceState = new GamePieceState(poseState, List.of());
  this.autoFactory = new AutoFactory(drive, poseState, this::alliance, now());
  lights.installPersistent(this::alliance, poseState::healthy, poseState::precise);
  ControlBindings.install(
      controls, this::alliance, drive, poseState, lights, superstructure, now());
}

/** 生产装配：按运行模式调用各模块的 Assembly，再交给构造器连接。 */
public static RobotContainer create(
    Mode mode, DriveConfig driveConfig, VisionConfig visionConfig,
    LightsConfig lightsConfig, ElevatorConfig elevatorConfig) {
  var poseState = new PoseState(Timer::getTimestamp);
  var driveBuilt = DriveAssembly.create(mode, driveConfig, Timer::getTimestamp, poseState);
  // …按模式创建 field、vision、lights、controls…
  var elevator = ElevatorAssembly.create(mode, elevatorConfig, RobotState::isEnabled).elevator();
  return new RobotContainer(poseState, new Modules(drive, controls, vision, field, elevator, lights));
}
```

- 联盟只有一个来源：私有常量 `ALLIANCE` 是 `MatchState::getAlliance`，生产入口把它交给 `ControlsAssembly`，实例方法 `alliance()` 也从它读取。
- `Robot` 改为调用 `RobotContainer.create(...)`。
- `RobotContainerTest` 用替身 IO 建好 `Drive`、`DriverControls`、`Vision`、`Field`、`Elevator`、`Lights`，再调用同一个构造器。原来由测试构造器在内部创建的 `Vision` 和 `Lights`，现在由测试显式创建。

### 读取方迁移

| 读取方 | 改动 |
| --- | --- |
| `DriveToPose`、`DriveWithHeading`、`FollowTrajectory`、`TeleopDrive`、`CharacterizeDrive` | 构造函数增加 `PoseState` 参数；位姿、速度、健康改读 `PoseState` |
| `WheelRadiusCalibration` | 构造函数增加 `PoseState` 参数；健康改读 `PoseState`，`rawHeading` 仍读 `Drive` |
| `ControlBindings.install` | 增加 `PoseState` 参数；`drive::getRotation` 改为 `poseState::getRotation` |
| `AutoFactory` | 增加 `PoseState` 参数，转交给 `FollowTrajectory` |
| `RobotContainer` | 灯效的供应者改为 `PoseState` 的方法；`beforeScheduler()` 调用 `drive.publishState()`；`afterScheduler()` 调用 `gamePieceState.update()`；新增 `poseState()` |
| `DriveAssembly.create` | 增加 `PoseState` 参数 |
| `opmode/utility` 下的标定 OpMode | 随命令构造函数的调整传入 `container.poseState()` |
| `GamePieceState` | 取代 `GamePieceVisualizer`；从 `PoseState` 读当前位姿 |
| `RobotComponentState` | 取代 `RobotVisualizer`；接收电梯高度的供应者 |

### 日志键与布局

| 改前 | 改后 |
| --- | --- |
| `Drive/FusedPose` | `RobotState/Pose/FusedPose` |
| `Drive/OdometryOnly` | `RobotState/Pose/OdometryOnly` |
| `Drive/Quality` | `RobotState/Pose/Quality` |
| `Drive/Healthy` | `RobotState/Pose/Healthy` |
| `Drive/PredictedPose` 等（没有生产调用方） | `RobotState/Pose/PredictedPose` 等 |
| `GamePieces/<key>` | `RobotState/GamePieces/<key>` |
| `Robot/Components` | `RobotState/RobotComponents` |

`dashboards/advantagescope/drive.json`、`auto.json`、`vision.json` 的两个位姿绑定改为新键。

### 测试调整

| 测试 | 调整 |
| --- | --- |
| `PoseStateTest`（新增，原名 `RobotStateTest`） | 接收与读取一致；初始状态不可用；静止、匀速直线、纯旋转、直线加旋转的预测；输入年龄计入外推时间；前瞻和输入年龄的上限；预测不改变状态 |
| `DriveStatePublishTest`（新增） | 读输入不发布，`publishState()` 才发布；融合视觉本身不发布，发布的是融合后的位姿；重置立即发布 |
| `GamePieceStateTest`（原 `GamePieceVisualizerTest`） | 构造方式改为传入已发布位姿的 `PoseState`；新增 `update()` 之后 `getPieces(key)` 的用例；日志前缀改为 `RobotState/GamePieces/` |
| `GamePieceStateFixture`（原 `GamePieceVisualizerFixture`） | 每周期先把场景里的位姿发布给 `PoseState`，再更新道具状态；不再输出与道具无关的 `Robot/Components` |
| `RobotComponentStateTest`（原 `RobotVisualizerTest`） | 组装函数的用例不变；新增 `update()` 之后 `getComponents()` 的用例 |
| `DrivePoseEstimatorTest` | 预测相关的断言移到 `PoseStateTest` |
| `RobotContainerTest`、`DriveAssistTest`、`FollowTrajectoryTest`、`VisionTest`、`FrameObservationTest`、`DriveIOSimTest` | 显式创建 `PoseState` 并传给 `Drive` 和命令；模拟周期的辅助方法在 `readInputs()` 之后调用 `publishState()`；位姿断言改读 `PoseState`。`RobotContainerTest` 另外用替身 IO 建好各模块，调用与生产相同的构造器 |
| `support/FakeDriveIO`、`SuperstructureTest` | 不变 |

### 文档同步

| 文件 | 改动 |
| --- | --- |
| `src/main/java/frc/robot/robotstate/AGENTS.md`（新增） | 模块规则：什么放进这里、类风格、使用方式、新增一个状态的步骤、改动后验证 |
| `dashboards/advantagescope/README.md`、`dashboards/advantagescope/assets/Robot_1778_2025/SOURCE.md` | 机器人组件的日志键改为 `RobotState/RobotComponents` |
| `AGENTS.md` | 目录结构加入 `robotstate/`；第 2 节增加“新增一个全局状态”一行；第 3 节改为查 `PoseState`；第 5 节改写位姿读取的规则，新增“全局状态只放在 robotstate”，删掉与 WPILib `RobotState` 同名的处理；第 6 节增加入口 |
| `ARCHITECTURE.md` | 数据流和主循环表加入 `PoseState`、`GamePieceState`；第 3 节的职责归属同步；开头说明 `robotstate/` |
| `src/main/java/frc/robot/subsystems/AGENTS.md` | 位姿估计一段按新分工改写；`RobotContainer` 一段说明生产入口和唯一的构造器 |
| `src/main/java/frc/robot/subsystems/drive/AGENTS.md` | “位姿估计”一节：`Drive` 的对外接口、发布时机和日志划分 |
| `docs/guidance/localization-walkthrough.md` | 读取入口、发布时机和日志改为新分工 |
| `docs/reference/logging.md`、`coordinates-config.md`、`verification-scenarios.md`、`commands-v3-architecture.md`、`module-template.md` | 日志键、类名和读取入口同步 |
| `docs/guidance/development.md`、`tuning.md`、`workspace-setup.md`，`dashboards/advantagescope/README.md`，`.agents/skills/frc-debug/SKILL.md`，`src/main/java/frc/robot/subsystems/vision/AGENTS.md`，`scripts/wpilog_query.py` 的注释示例 | 引用的日志键改为新键 |

### 实施顺序

1. 在未改代码的任务分支上跑基线构建，录一份含视觉融合的仿真日志。
2. 新增 `DriveStateSnapshot` 和 `PoseState`，写 `PoseStateTest`。
3. `Drive` 新增 `publishState()`，`DriveAssembly`、`RobotContainer` 完成装配。
4. 迁移读取方，收紧 `Drive` 的读取方法，调整测试。
5. 统一 `RobotContainer` 的构造器。
6. 建立 `robotstate/` 包，把 `GamePieceVisualizer` 改为 `GamePieceState`，统一日志键和类风格。
7. 同步文档、布局和日志键引用，写模块的 `AGENTS.md`。
8. 按 test-plan 验证，写 report。

### 风险

- 底盘命令同时持有 `Drive` 和 `PoseState`，构造参数增多。254 的命令也是同时持有底盘和它的 `RobotState`。
- `drive.publishState()` 由容器每周期调用。新增其他周期入口时也要调用，否则 `PoseState` 停留在上一份状态；模拟周期的测试辅助方法同样要调用。
- 日志键改名后，按旧键取数的布局、脚本和文档都要同步。
- `GamePieceState` 目前没有代码读取 `getPieces`，只有 AdvantageScope 显示它的日志。读取接口是按“道具位姿是全局状态”的定位提供的，接入使用方时再补对应的用例。

## 改动对应

| 需求 | 涉及文件或行为 | 实施方式 | 验证 |
| --- | --- | --- | --- |
| FR-001 | `robotstate/PoseState.java`、`RobotContainer.java` | 容器创建 `PoseState` 并装配；它只引用 `DriveStateSnapshot` | test-plan 第 1 节 |
| FR-002 | `Drive.java`、`RobotContainer.java`、`subsystems/drive/DriveStateSnapshot.java` | 容器每周期调用一次 `publishState()`；`resetPose()` 内部发布 | test-plan 第 1、2 节 |
| FR-003 | 底盘命令、`ControlBindings`、`AutoFactory`、`RobotContainer`、`Drive.java` | 读取方改读 `PoseState`；`Drive` 的读取方法删除或改为私有 | test-plan 第 1、2、4 节 |
| FR-004 | `DrivePoseEstimator` | 不改动融合；回放对照 | test-plan 第 3 节 |
| FR-005 | `robotstate/PoseState.java`、`DrivePoseEstimator.java` | 预测迁到 `PoseState`，按确认的时间定义实现 | test-plan 第 2 节 |
| FR-006 | AGENTS、ARCHITECTURE、docs | 按文档同步表更新 | test-plan 第 1 节 |
| FR-007 | `robotstate/PoseState.java`、`robotstate/GamePieceState.java`、`DrivePoseEstimator.java`、`Drive.java`、布局和文档 | 状态日志键迁到 `RobotState/<状态名>/` | test-plan 第 1、3 节 |
| FR-008 | `RobotContainer.java`、`Robot.java`、`RobotContainerTest.java` | 只保留一个构造器；生产入口改为静态工厂；测试走同一个构造器 | test-plan 第 1、2 节 |
| FR-009 | `robotstate/GamePieceState.java`、`GamePieceStateTest.java`、`GamePieceStateFixture.java` | 保存变换结果并提供 `getPieces(key)` | test-plan 第 2 节 |
| FR-010 | `robotstate/AGENTS.md`、`AGENTS.md` | 写明类风格、使用方式和新增做法 | 阅读检查 |
| FR-011 | `robotstate/RobotComponentState.java`、`RobotComponentStateTest.java`、`RobotContainer.java` | 保存组装结果并提供 `getComponents()`；日志键改名 | test-plan 第 1、2 节 |
