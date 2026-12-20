# 调研记录

- [1678 C2026-Public 0f403dd · Drive.addVisionUpdate](https://github.com/frc1678/C2026-Public/blob/0f403dd8f3ad1f7d0dbe0c1bd23b24c210f41677/src/main/java/frc/robot/subsystems/drive/Drive.java#L411-L417) 将带时间和权重的观测传给底盘。沿用加权观测与显式重置分离的做法，保留本项目 WPILib 估计器。
- [2910 2026CompetitionRobot 921c85b · VisionSubsystem](https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/subsystems/vision/VisionSubsystem.java#L25-L38) 汇总观测交给 RobotState。保留观测边界，本项目由 Drive 负责融合。
- [254 FRC-2025 ae1aa58 · DriveIOHardware.addVisionMeasurement](https://github.com/Team254/FRC-2025-Public/blob/ae1aa582b1cadb8462e6cb90718880d11a8f42b1/src/main/java/com/team254/frc2025/subsystems/drive/DriveIOHardware.java#L92-L104) 将视觉估计交给底盘后端。仅参考观测传递，不引入第二个位姿源。

r2 的 `VisionObservation.hasHeading` 用来决定是否融合航向，`suitableForInitialization` 才表示能建立基准。独立航向和标签数量是两个条件。

## r3 补充

- [PhotonVision 36248706 · PhotonPoseEstimator](https://github.com/PhotonVision/photonvision/blob/36248706/photon-lib/src/main/java/org/photonvision/PhotonPoseEstimator.java#L335-L402) 的自由朝向保留地面约束。该版仍读航向缓冲。沿用官方解算，区分自由解与受历史约束的解，不直接把后者改标为独立。见[原始接口调研](../20261205-vision-constrained-pnp/research.md)。
- [6766 dbbac62 · Vision](https://github.com/ATOM-STORM-6766/AdvantageKit6766/blob/dbbac622ee3f46ec9aa9adb29ee2e17dcf1708d7/src/main/java/frc/robot/subsystems/vision/Vision.java#L99-L146) 让低歧义的完整 PnP 修正航向。[254 ae1aa58 · VisionSubsystem](https://github.com/Team254/FRC-2025-Public/blob/ae1aa582b1cadb8462e6cb90718880d11a8f42b1/src/main/java/com/team254/frc2025/subsystems/vision/VisionSubsystem.java#L169-L361) 同时考虑面积、歧义及角差。采用质量分层，不照搬其他镜头阈值。
- [6328 5f53c92 · Vision](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/subsystems/vision/Vision.java#L157-L257) 单标签借已有朝向选解。[1678 0f403dd · CamerasConstants](https://github.com/frc1678/C2026-Public/blob/0f403dd8f3ad1f7d0dbe0c1bd23b24c210f41677/src/main/java/frc/robot/subsystems/vision/CamerasConstants.java#L43-L45) 极低权重使用视觉航向。[2910 921c85b · VisionIOLimelight](https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/subsystems/vision/VisionIOLimelight.java#L162-L197) 用既有朝向反推平移。保留历史辅助只纠正平移的做法。
- r2 桌面对照中，2.5 m 理想角点配 5° 历史偏差，受约束输出仍偏约 5° 和 22 cm。使能后连续输入 1000 帧理想多标签，估计趋于 (4 m, 3 m, 30°) 仍无许可。故分开检查独立性和收敛。两项为合成输入，不代表实车精度。
