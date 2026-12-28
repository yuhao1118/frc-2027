# 车实际到第 3 门时，再让机构开始动作

[方法索引](../plan.md#方法索引) · [验证](../test-plan.md) · [本轮前的设计对照](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/specs/20261227-code-readability/examples/GateActions.md)

**采用现有门序的通过通知。** 正赛 Auto 知道第 3 门的含义，跟随器知道本拍是否过门。两者之间只传一个从 1 开始、跨停车段不重排的门号。练习单点和三桩都不注册电梯动作。

## 为什么没有直接接现成事件调度器

| 入口 | 实际依赖 | 在这里缺少什么 |
| --- | --- | --- |
| [Choreo 事件标记](https://choreo.autos/usage/editing-paths/#event-markers) 与 `AutoTrajectory.atTime / atPose` | 已求解轨迹上的事件时间或关联位姿 | 我们读取 `params.waypoints`，路径和时间在启动后生成。重复经过同一位置还要辨别方向和轮次 |
| [PathPlanner EventScheduler](https://pathplanner.dev/api/java/com/pathplanner/lib/events/EventScheduler.html) | 轨迹携带的事件队列，按传入时间推进 | 当前 `fromPathPoints` 生成的轨迹没有这些标记。相位可能被门限制，重建后时间也会改变 |
| [当前跟随器](../../../src/main/java/frc/robot/pathplanning/follower/GatedTrajectoryFollower.java) | `Step.passedGate` 和现有方向、净距、停稳检查 | 直接在确认当拍通知 OpMode 即可 |

另外，项目锁定的 Choreo 2027.0.0-alpha-3 和 PathPlanner 2027.0.0-alpha-4.1 上述命令接口使用 `org.wpilib.command2`，工程使用 Commands v3。版本依据见[调研](../research.md#过门事件的选择)。保留现有搜索、生成与编辑工具。

## 交付顺序

当前[命令实现](PathfindToPose.md#跟随时先处理这一拍)检查完实测过门，再由 `PathfindThroughPoses.follow` 记录并通知。原来由 [GateActions](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/main/java/frc/robot/pathplanning/execution/GateActions.java) 维护动作表、放行与超时，真实练习没有登记动作。现在 `step` 只在过门的那一拍交付门对象。`MotionChecks.advanceReference` 确认方向与净距后，命令才调用监听者。没有编辑门的单点不会收到伪造的过门事件。

```java
var gate = step.passedGate();

if (gate != null) {
  Logger.recordOutput("Pathfinding/Passed", gate.number());
  gateListener.accept(gate.number());
}
```

正赛使用示意。`lift` 由赛季 OpMode 持有，`gates` 是该趟门序，`clearance` 是这趟额外的通行条件，`permitted` 是调用者提供的动态许可。注册发生在调度之前，回调只提交请求。

```java
var path =
    new PathfindThroughPoses(
        container.drive(), container.poseState(), container.now(), container.planner(),
        NAME, "AUTONOMOUS", gates, clearance, permitted);
path.onGatePassed(
    number -> {
      if (number == 3) {
        lift = container.superstructure().request(Goal.UPPER);
      }
    });
```

- **边走边准备。** 只调用 [Superstructure.request](../../../src/main/java/frc/robot/superstructure/Superstructure.java)。当前根图负责机构状态，拒绝或故障不自动解锁。回调里不等待，不启动第二张根图。
- **不到位就不能继续。** 将这一门设为前一趟的终点。OpMode 先核实收到终点通知并停车，再按该动作的 `ready()`、终态及本动作时限决定是否启动下一趟。模式退出时撤回自己尚未完成的请求。内部停车门会自动续段，不能把一次通知当成等待屏障。
- **要加提前量。** 能用位置描述就增设有明确含义的预备门。按剩余时间触发或带条件重试属于新的策略，当前没有放进库里。

## 验证了什么

[RobotContainerTest](../../../src/test/java/frc/robot/RobotContainerTest.java) 用真实调度器、既有根图和替身 IO 运行。先预览、提前取消，确认零请求和停车。再调度并让实测位姿通过第 1 门，真实 `request(Goal.UPPER)` 被调用一次，状态为 `RUNNING`，根图仍在。只验证提交，没有宣称电梯已到位。[PathfindToPoseTest](../../../src/test/java/frc/robot/commands/drive/PathfindToPoseTest.java) 另验中途停车后仍只收到 1、2、3。
