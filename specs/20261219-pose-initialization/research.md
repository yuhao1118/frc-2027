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

## r4 实现依据

沿用上述 PhotonVision 和队伍对照，厂商算法与权重不变。以下是对本仓库 PR #13 `70b178c` 的复查。

- `Vision.updateInputs` 按相机索引打破时间平局，`DrivePoseEstimator.addVisionObservation` 可能在第一台相机达标时立即确认，`VisionConvergence.observe` 又忽略同一时间的后续累计。用现有 Vision、Drive、PoseState 和静止轮组输入，前四次多标签吻合，第五次两相机同曝相差 30 cm。交换编号得到相反许可。两台都吻合但分别提供单、多标签时也有顺序差异。七份 r3 整车日志没有这样的同曝样本，需明确的回归用例。
- `FrameObservation.Solver` 在 r3 前已经存在。参考 `vision/VisionSimProducer` 与 `drive/DrivePoseEstimator` 的包内独立类，把相机长期使用的算法和每帧短期数据分开。保留 r3 的 `VisionConvergence`，由单一对象管理确认状态，避免每处失效分支都要记住两套清理规则。

## 下次多接一路 Limelight 时

此次只评估复用范围。假设保留三台 PhotonVision，再加一台 Limelight。当前 PR 没有接入设备、增加依赖或更改日志结构。

| 位置 | 可以保留的部分 | 接入时需要做的事 |
| --- | --- | --- |
| 相机读取与装配 | `VisionIO` 和 `VisionIOGroup` 已经能组合不同实现，保留来源、连接状态、帧和标签索引 | 新增 `VisionIOLimelight`。`VisionIOCombatA.buildCameras` 目前把每个配置都建成 `PhotonCamera`，B 共用这个入口。配置要能分辨设备，装配时按设备选择读取端 |
| 每张照片的含义 | `FrameObservation` 的位姿、时间、质量和回放边界 | `PhotonFrameSolver` 只接收 PhotonVision 结果。Limelight 已有整车位姿，先统一蓝方坐标、角度单位和曝光时间，避免重复应用安装偏移或延迟。对齐场地图和标签 ID，定义缺失同步信息的记录方式 |
| 筛选、去重和确认 | `Vision`、`VisionObservation`、`DrivePoseEstimator`、`FieldPoseConfirmation`、`PoseState` 和对位命令 | `FrameObservation.headingSource` 与 `rejection` 仍有策略白名单。增加策略时保留旧枚举序号，明确朝向来源、单标签质量与新设备的误差权重。两台设备分别校时，不能假定会同时曝光 |
| 仿真和回放 | 回放能恢复统一记录，重算筛选与融合。用同一组观测可以测试不同读取端 | `VisionIOPhotonVisionSim` 目前将所有相机当 PhotonVision。须明确哪些设备有仿真支持。回放解算后的帧不能检验 Limelight 的原始网络数据解析 |

### 如何判断朝向能否独立使用

[Limelight 的网络字段](https://docs.limelightvision.io/docs/docs-limelight/apis/complete-networktables-api)提供蓝方整车位姿、总延迟、标签数和平均距离。[MegaTag2 说明](https://docs.limelightvision.io/docs/docs-limelight/pipeline-apriltag/apriltag-robot-localization-megatag2)要求已知机器人朝向。例如用机器人自己的 30° 朝向辅助计算，返回的 30° 不能再当成第二次测量。即使看见三个标签，也应归为 `ASSISTED`，只修正平移。若要独立确认，再评估[原始 MegaTag](https://docs.limelightvision.io/docs/docs-limelight/pipeline-apriltag/apriltag-robot-localization)的独立多标签结果，先做实测。每台相机每次曝光只交付一个解。

与[三队的实现对照](../20261205-vision-constrained-pnp/research.md#2-三队参考源码)一致，本次复核了 [1678 的朝向输入](https://github.com/frc1678/C2026-Public/blob/0f403dd8f3ad1f7d0dbe0c1bd23b24c210f41677/src/main/java/frc/lib/io/vision/limelight/AprilTagLimelightCameraIO.java#L24-L49)、[2910 的辅助解](https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/subsystems/vision/VisionIOLimelight.java#L162-L197)和 [254 对同一张图择一使用](https://github.com/Team254/FRC-2025-Public/blob/ae1aa582b1cadb8462e6cb90718880d11a8f42b1/src/main/java/com/team254/frc2025/subsystems/vision/VisionSubsystem.java#L177-L214)。借鉴设备各自转换、同一帧择一交付的做法，保留本项目的底盘融合和确认条件。暂不引入通用求解器接口。
