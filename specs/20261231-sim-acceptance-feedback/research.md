# 依据

- 本仓库 `7907ccc` 的 MotorWiring 用同一组机械量构造 ElevatorSim 并算转子换算比。PhoenixElevator.writeSensors 在模型位置上叠加零位偏置。应从偏置前取数。原 Elevator.recordOutputs 两组字段都取自 inputs，无法独立取证。
- PathfindChecks 已区分真值与融合值，单点停车使用 ResolvedGoal。SimLog.Frame.summary 只读取字符串，不能用它解释 Pose2d。训练布局已展示 Pathfinding/Reason，可直接区分拒绝分支。
- 沿用[原生导航调研](../20261230-native-pathplanner/research.md)记录的 254 PathfindingAutoAlignCommand、1678 AutoModeBase 和 2910 AutoFactory 的起步、限时与后续动作分工。保持已有控制与工位检查，外队的控制结果无法代替本车独立测量。
