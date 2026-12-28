# 先确定可走的形状，再给它分配时间

## 场边想让第 7 门慢一点

在 Choreo 里改这一段的速度或加速度约束。[GatePathBuilder](../../../src/main/java/frc/robot/pathplanning/planner/GatePathBuilder.java) 取相邻两门和底盘能力的交集。用 `Pathfinding/Passed` 找到门号，比较实际速度、`Drive/RequestedVelocity` 和 `Drive/ExecutableVelocity`。纠偏另看[调参](TunableDouble.md)。

## 单点绕障

[RoutePlanner](RoutePlanner.md#远点的轮询) 先选定可走的点列。[TrajectoryGenerator](../../../src/main/java/frc/robot/pathplanning/planner/TrajectoryGenerator.java) 从终点反推制动和弯速，单点再用 `reduceSpeedPeaks` 平滑相邻弯道间的速度尖峰。PathPlanner 正向、反向计算都已按每点约束限速，删去了重复核对速度上限的循环。

## 三桩六圈

[接门](RoutePlanner.md#带门的轮询)后从实测位置复核首边。按原生时间表计算额外六圈的梯形角速度，并检查合成轮速。编辑器额外收紧的区间加速度需要按相邻状态的速度变化量复核。

相邻点都停车时，原生时间表可能返回重复时间。两种任务都在库边界拒绝不递增的时间和非有限速度。普通段直接采样，额外整圈用 [TrajectorySegment.sample](../../../src/main/java/frc/robot/pathplanning/planner/TrajectorySegment.java) 在副本上写连续角度与角速度。
