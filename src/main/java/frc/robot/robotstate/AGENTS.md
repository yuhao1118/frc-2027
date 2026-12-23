# 全局状态规则

`robotstate/` 放需要被多个模块读取的全局状态。每个状态是一个 `XxxState` 类：生产方每周期发布一次，状态类保存最新一份并记录日志，消费方只调用读取方法。

## 现有状态

| 类 | 内容 | 生产方 | 消费方 | 日志 |
| --- | --- | --- | --- | --- |
| `PoseState` | 位姿、速度、定位健康状态和预测 | `Drive.publishState()`，每周期一次；`resetPose()` 之后立即再发布一次 | 底盘命令、`ControlBindings`、`AutoFactory`、灯效、`GamePieceState`、SubZero 的 Reef 许可 | `RobotState/Pose/*` |
| [PowerState](PowerState.java) | 动作意图、生效档位、原因、电压、正向供电合计和完整性 | 调度后 [PowerManager.publishState()](../subsystems/power/PowerManager.java) 调用 `accept` 发布一次 | [Drive.writeOutputs()](../subsystems/drive/Drive.java)、[Elevator.writeOutputs()](../subsystems/elevator/Elevator.java) 及已装配的手臂、intake 读取 `getProfile()` | `RobotState/Power/*` |
| `HealthState` | 定位、电梯、相机、遥控手柄异常，SubZero 机构故障及已装配电机的[启动限流故障](../../../../../../docs/reference/logging.md#启动限流故障) | `afterScheduler` 末尾读取本周期已有快照，每周期更新，变化才记录 | 驾驶端摘要，代码用 `getIssues()` 读取，不参与控制 | `RobotState/Health/Issues` |
| `GamePieceState` | 场地坐标道具。SubZero 按持料和组件挂点发布 Coral、Algae，未持有时为空 | 容器每周期在输出阶段调用 `update()`，从 `PoseState` 取当前位姿 | 目前只有 AdvantageScope 显示；代码里用 `getPieces(key)` 读取 | `RobotState/GamePieces/<key>` |
| `RobotComponentState` | 车身局部的 9 项组件。SubZero 关节未就绪时为空 | 容器每周期在输出阶段调用 `update()`，读电梯高度和已装配的关节输入 | 目前只有 AdvantageScope 显示；代码里用 `getComponents()` 读取 | `RobotState/RobotComponents`、`RobotState/ComponentsAvailable` |

## 类的风格

- 普通类，不是 Mechanism，不占用资源，不进调度器；由 `RobotContainer` 创建，只在主线程访问，不读硬件。
- 文件开头写 2–3 行中文说明：是什么状态、谁发布、谁读取。
- 构造函数只接收依赖：时钟、其他状态类、来源的供应者。
- 发布用一个方法，每周期调用一次。来源能主动推送时用 `accept(快照)`；来源只能被读取时用 `update()`，由状态类从构造时注入的供应者取数。
- 读取用 `get...()`、`is...()` 一类的方法，返回最新一份的值或不可变副本。读取不改变状态，也不触发计算来源。
- 日志在发布时记录，放在 `RobotState/<状态名>/` 下。通常每周期一条，`HealthState` 等按变化记录的字段以[日志契约](../../../../../../docs/reference/logging.md)为准。日志键改名时同步 AdvantageScope 布局和文档。
- 快照类型定义在生产方的包里，例如 `DriveStateSnapshot` 在 `subsystems/drive/`。状态类不定义生产方的数据。

## 使用方式

生产方每周期发布一次。下面是 `Drive` 的发布方法，由容器在视觉融合完成后调用：

```java
public void publishState() {
  var current = poseEstimator.current();
  poseState.accept(
      new DriveStateSnapshot(
          current.pose(), current.velocity(), current.timestamp(),
          poseEstimator.healthy(), poseEstimator.precise(),
          poseEstimator.odometryPose(), current.quality()));
}
```

消费方持有它需要的状态类，用的时候读取，不自己缓存：

```java
public TeleopDrive(Drive drive, PoseState poseState, Supplier<DriveRequest> requestSupplier) {
  this.drive = drive;
  this.poseState = poseState;
  // …
}

drive.runVelocity(DriveCommands.robotRelative(request, drive.driveModel(), poseState.getRotation()));
```

## 新增一个全局状态

以射球解为例：一个解算器根据当前位姿算出 hood 角度、飞轮转速和底盘朝向，上层流程和底盘都要用。

1. 在 `robotstate/` 新建 `ShotState`，按上面的风格写：构造函数接收需要的依赖（例如 `PoseState`），提供 `accept(ShotSolution)` 和读取方法，日志记录在 `RobotState/Shot/` 下。
2. 解算结果 `ShotSolution` 定义在解算器所在的包里。
3. 解算器每周期调用一次 `accept(...)`。调用点放在 `RobotContainer` 的固定阶段，和 `drive.publishState()`、`gamePieceState.update()` 一样。
4. 在 `RobotContainer` 创建 `ShotState`，交给解算器和消费方。
5. 补测试：发布之后读取一致；尚未发布时的读数；日志键。

不放进这里的情况：只在一个机构内部使用、别的模块不需要读取的状态留在机构里。

## 改动后验证

- 增删状态或改变发布时机时，同步上方清单、[架构数据流](../../../../../../ARCHITECTURE.md)和[日志契约](../../../../../../docs/reference/logging.md)中受影响的部分。按实际调用核对生产方和消费方。
- 改 `PowerState` 时检查 `PowerManagerTest` 及 `RobotContainerTest`。改 `HealthState` 时检查 `HealthStateTest`，机构故障接入见 `RobotContainerTest`。
- 改 `PoseState`：跑 `PoseStateTest`、`DriveStatePublishTest`，以及读取位姿的 `RobotContainerTest`、`DriveAssistTest`、`FollowTrajectoryTest`、`VisionTest`。
- 改 `GamePieceState`：跑 `GamePieceStateTest`，其中包含 SIM 记录与 REPLAY 恢复的一致性检查。
- 改 `RobotComponentState`：跑 `RobotComponentStateTest`。
- 改日志键：同步 `dashboards/advantagescope/` 的布局和 `docs/reference/logging.md`。

相关：[根 AGENTS](../../../../../../AGENTS.md) · [子系统 AGENTS](../subsystems/AGENTS.md) · [底盘 AGENTS](../subsystems/drive/AGENTS.md) · [坐标配置](../../../../../../docs/reference/coordinates-config.md) · [日志契约](../../../../../../docs/reference/logging.md)
