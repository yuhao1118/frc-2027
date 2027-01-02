# 全局状态规则

`robotstate/` 放需要被多个模块读取的全局状态。每个状态是一个 `XxxState` 类：生产方每周期发布一次，状态类保存最新一份并记录日志，消费方只调用读取方法。

## 现有状态

| 类 | 内容 | 生产方 | 消费方 | 日志 |
| --- | --- | --- | --- | --- |
| [PoseState](PoseState.java) | 位姿、速度、定位健康状态、历史采样和预测 | `Drive.publishState()`，每周期一次；`resetPose()` 之后立即再发布一次 | [单点与多点寻路](../commands/drive/AGENTS.md#动态寻路)、直接对位、沿线驾驶、底盘命令、`ControlBindings`、灯效、`GamePieceState`、`ObjectDetector`、`PathPlannerBridge` | `RobotState/Pose/*` |
| [ObstacleState](ObstacleState.java) | 车辆场地中心、曝光时间及连续三次单车观测估算的速度 | [ObjectDetector.update](../subsystems/vision/ObjectDetector.java) 通过 `acceptObservation` 交付车辆观测。未装镜头时保持空组 | [PathPlannerBridge](../pathplanning/PathPlannerBridge.java) 每拍在调度前读取并扩成禁行框 | `RobotState/Obstacles/*` |
| [PowerState](PowerState.java) | 动作意图、生效档位、原因、电压、正向供电合计和完整性 | 调度后 [PowerManager.publishState()](../subsystems/power/PowerManager.java) 调用 `accept` 发布一次 | [Drive.writeOutputs()](../subsystems/drive/Drive.java) 和 [Elevator.writeOutputs()](../subsystems/elevator/Elevator.java) 读取 `getProfile()` | `RobotState/Power/*` |
| `HealthState` | 定位、电梯、相机、遥控手柄异常，以及底盘和电梯的[启动限流故障](../../../../../../docs/reference/logging.md#启动限流故障) | `afterScheduler` 末尾读取本周期已有快照，每周期更新，变化才记录 | 驾驶端摘要，代码用 `getIssues()` 读取，不参与控制 | `RobotState/Health/Issues` |
| [GamePieceState](GamePieceState.java) | 地面二维中心和车载三维位姿 | 调度前 `acceptObservation` 接收与车辆镜头同格式的 [ObjectObservation](../lib/vision/ObjectObservation.java)，调度后 `update()` 只按当前车姿变换车载挂点。两个来源各发布一次 | `PracticeCycleOpMode` 通过 `getGround()` 读取同曝光的道具，`getPieces(key)` 只读车载挂点 | `RobotState/GroundPieces/Centers`、`RobotState/GamePieces/<key>` |
| `RobotComponentState` | 9 项机器人组件在机器人坐标系下的位姿，供 AdvantageScope 显示关节 | 容器每周期在输出阶段调用 `update()`，从电梯高度的供应者取数 | 目前只有 AdvantageScope 显示；代码里用 `getComponents()` 读取 | `RobotState/RobotComponents` |

## 类的风格

- 普通类，不是 Mechanism，不占用资源，不进调度器；由 `RobotContainer` 创建，只在主线程访问，不读硬件。
- 文件开头写 2–3 行中文说明：是什么状态、谁发布、谁读取。
- 构造函数只接收依赖：时钟、其他状态类、来源的供应者。
- 发布用一个方法，每周期调用一次。来源能主动推送时用 `accept(快照)`；来源只能被读取时用 `update()`，由状态类从构造时注入的供应者取数。
- 读取用 `get...()`、`is...()` 一类的方法，返回最新一份的值或不可变副本。读取不改变状态，也不触发计算来源。
- 日志在发布时记录，放在 `RobotState/<状态名>/` 下。通常每周期一条，`HealthState` 等按变化记录的字段以[日志契约](../../../../../../docs/reference/logging.md)为准。日志键改名时同步 AdvantageScope 布局和文档。
- 发布和读取共用同一份快照。仅用于状态发布的数据放在对应状态类里，例如 `PoseState.Snapshot`。生产方已有合用的结果类型时直接传入。

## 使用方式

生产方每周期发布一次。`Vision.updateInputs()` 在标签融合完成后调用以下方法。物体投影通过 `PoseState.getPoseAt` 复用同一份历史，超出已发布的时段返回空。

```java
public void publishState() {
  poseState.accept(poseEstimator.current(), poseEstimator::samplePose);
}
```

消费方持有它需要的状态类，用的时候读取，不自己缓存：

```java
public TeleopDrive(Drive drive, PoseState poseState, Supplier<DriveRequest> requestSupplier) {
  this.drive = drive;
  this.poseState = poseState;
  // …
}

var robotVelocity = request.velocityIn(drive.limits(), poseState.getRotation());
drive.runVelocity(robotVelocity);
```

## 新增一个全局状态

以射球解为例：一个解算器根据当前位姿算出 hood 角度、飞轮转速和底盘朝向，上层流程和底盘都要用。

1. 在 `robotstate/` 新建 `ShotState`，按上面的风格写：构造函数接收需要的依赖（例如 `PoseState`），提供 `accept(ShotSolution)` 和读取方法，日志记录在 `RobotState/Shot/` 下。
2. 解算结果 `ShotSolution` 定义在解算器所在的包里。
3. 解算器每周期调用一次 `accept(...)`。在主循环的固定阶段发布，例如视觉内的 `drive.publishState()` 和调度后的 `gamePieceState.update()`。
4. 在 `RobotContainer` 创建 `ShotState`，交给解算器和消费方。
5. 用同一条发布与消费路径核对初值、发布后的读数和日志。只为现有证据覆盖不到的[真实回归](../../../../../../docs/guidance/development.md#哪些测试值得提交)补测试。

不放进这里的情况：只在一个机构内部使用、别的模块不需要读取的状态留在机构里。

## 改动后验证

按实际影响从下列测试中选择，已由同一组测试覆盖的行为无需重复跑。

- 增删状态或改变发布时机时，同步上方清单、[架构数据流](../../../../../../ARCHITECTURE.md)和[日志契约](../../../../../../docs/reference/logging.md)中受影响的部分。按实际调用核对生产方和消费方。
- 改 `PowerState` 时检查 `PowerManagerTest` 及 `RobotContainerTest`。改 `HealthState` 时检查 `RobotContainerTest` 的故障摘要、恢复和各电机限流读回。
- 改 `ObstacleState` 时用 `ObjectDetectorTest`、`PathfindToPoseTest`、`FollowPathTest` 和训练场 `avoid` 场景核对发布和撤销。
- 改 `PoseState`：跑 `PoseStateTest`、`DriveStatePublishTest`，以及读取位姿的 `RobotContainerTest`、`DriveAssistTest`、`PathfindToPoseTest`、`FollowPathTest`、`VisionTest`。
- 改 `GamePieceState` 时跑 `ObjectDetectorTest` 和 `GamePieceStateTest`，其中包含 SIM 记录与 REPLAY 恢复的一致性检查。
- 改 `RobotComponentState`：跑 `RobotComponentStateTest`。
- 改日志键：同步 `dashboards/advantagescope/` 的布局和 `docs/reference/logging.md`。

相关：[根 AGENTS](../../../../../../AGENTS.md) · [子系统 AGENTS](../subsystems/AGENTS.md) · [底盘 AGENTS](../subsystems/drive/AGENTS.md) · [坐标配置](../../../../../../docs/reference/coordinates-config.md) · [日志契约](../../../../../../docs/reference/logging.md)
