# 调研记录

- [1678 C2026-Public 0f403dd · Drive.addVisionUpdate](https://github.com/frc1678/C2026-Public/blob/0f403dd8f3ad1f7d0dbe0c1bd23b24c210f41677/src/main/java/frc/robot/subsystems/drive/Drive.java#L411-L417) 将带时间和权重的观测传给底盘。沿用加权观测与显式重置分离的做法，保留本项目 WPILib 估计器。
- [2910 2026CompetitionRobot 921c85b · VisionSubsystem](https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/subsystems/vision/VisionSubsystem.java#L25-L38) 汇总观测交给 RobotState。保留观测边界，本项目由 Drive 负责融合。
- [254 FRC-2025 ae1aa58 · DriveIOHardware.addVisionMeasurement](https://github.com/Team254/FRC-2025-Public/blob/ae1aa582b1cadb8462e6cb90718880d11a8f42b1/src/main/java/com/team254/frc2025/subsystems/drive/DriveIOHardware.java#L92-L104) 将视觉估计交给底盘后端。仅参考观测传递，不引入第二个位姿源。

本项目 `VisionObservation.hasHeading` 用来决定是否融合航向，`suitableForInitialization` 才表示能建立基准。独立航向和标签数量是两个条件。
