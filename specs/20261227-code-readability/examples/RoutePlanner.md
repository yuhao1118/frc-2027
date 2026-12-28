# 单点搜索，多点逐门连接

## 入口

[RoutePlanner](../../../src/main/java/frc/robot/pathplanning/planner/RoutePlanner.java) 的两个 `start` 分别接受单目标和剩余门序。首个请求立即提交。主线程在调度前由 [GridSearch](../../../src/main/java/frc/robot/pathplanning/planner/GridSearch.java) 采集本拍原生点列，回放从记录恢复。两个命令共用 `DriveCommands.awaitRoute`，恢复调度后才 `poll`。原生接口和等待时长见[实测](../report.md)。

### 远点的轮询

单点检查原始候选的起终点、有限性和实测漂移，再做平滑。平滑可能切入墙角，此时保留检查原始折线的机会。两条线都不通就等待新的原生候选，绝不直接开向目标。

### 带门的轮询

每一道门都由 GridSearch 搜索。[GatePathBuilder](../../../src/main/java/frc/robot/pathplanning/planner/GatePathBuilder.java) 保留远离端点的绕行采样，按车身对角轮心距预留切向过渡。原生点列不能保证指定门向，接入后逐边复核净空、转折和末向。未通过的候选不会写入已连接的段。

## 只建下一段

每拍最多接一门。还有门时立即提交下一请求。接到停车门就结束搜索，下一拍按实测起点复核首边，交给[定时](TrajectoryGenerator.md)。本段走完后，下一段使用新的实测位姿与速度。

## 保留哪一个例外

LocalADStar 同格更新可能沿用较早的起点坐标。只有候选起点与请求同格、实测漂移不超过 5 cm、末端吻合时才允许接回当前位姿。接好的线仍须可通行。原始点列留作回放依据。
