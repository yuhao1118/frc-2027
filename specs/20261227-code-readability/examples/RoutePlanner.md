# 单点搜索，多点逐门连接

## 入口

1. [RoutePlanner.startPathSearch](../../../src/main/java/frc/robot/pathplanning/planner/RoutePlanner.java) 接收目标或剩余门序，立即提交第一次搜索。命令在 `DriveCommands.awaitTrajectory` 中停车并让出调度。
2. 下一拍调度前，`readPathInputs` 让 [GridSearch](../../../src/main/java/frc/robot/pathplanning/planner/GridSearch.java) 调用 `isNewPathAvailable()`，有新路径才用 `getCurrentPath(...)` 读原始点列。无论有没有新路径，都调用 `Logger.processInputs` 记录或恢复本拍输入。
3. 命令恢复后先检查接管、定位、许可和时限。`advancePlanning` 使用本拍输入，直接交付 `TrajectorySegment`，或返回 `PlanningStatus.IN_PROGRESS` / `FAILED`。仍在规划就继续停车等待，失败记 `FAULT` 并退出。

### 单点如何采用候选

单点检查原始候选的起终点、有限性和实测漂移，再做平滑。平滑可能切入墙角，此时保留检查原始折线的机会。两条线都不通就等待新的原生候选，绝不直接开向目标。

### 多点如何接门

每一道门都由 GridSearch 搜索。[GatePathBuilder](../../../src/main/java/frc/robot/pathplanning/planner/GatePathBuilder.java) 保留远离端点的绕行采样，按车身对角轮心距预留切向过渡。原生点列不能保证指定门向，接入后逐边复核净空、转折和末向。未通过的候选不会写入已连接的段。

## 只建下一段

每拍最多接一门。还有门时立即提交下一请求。接到停车门就结束搜索，下一拍按实测起点复核首边，交给[定时](TrajectoryGenerator.md)。本段走完后，下一段使用新的实测位姿与速度。

## 保留哪一个例外

LocalADStar 同格更新可能沿用较早的起点坐标。只有候选起点与请求同格、实测漂移不超过 5 cm、末端吻合时才允许接回当前位姿。接好的线仍须可通行。原始点列留作回放依据。
