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

以下是 r4 的接入评估。最终实现见 [r6](#r6-官方整帧与仿真)。

r4 只评估复用范围。假设保留三台 PhotonVision，再加一台 Limelight。截至 r4 没有接入设备、增加依赖或更改日志结构。

| 位置 | 可以保留的部分 | 接入时需要做的事 |
| --- | --- | --- |
| 相机读取与装配 | `VisionIO` 和 `VisionIOGroup` 已经能组合不同实现，保留来源、连接状态、帧和标签索引 | 新增 `VisionIOLimelight`。`VisionIOCombatA.buildCameras` 目前把每个配置都建成 `PhotonCamera`，B 共用这个入口。配置要能分辨设备，装配时按设备选择读取端 |
| 每张照片的含义 | `FrameObservation` 的位姿、时间、质量和回放边界 | `PhotonFrameSolver` 只接收 PhotonVision 结果。Limelight 已有整车位姿，先统一蓝方坐标、角度单位和曝光时间，避免重复应用安装偏移或延迟。对齐场地图和标签 ID，定义缺失同步信息的记录方式 |
| 筛选、去重和确认 | `Vision`、`VisionObservation`、`DrivePoseEstimator`、`FieldPoseConfirmation`、`PoseState` 和对位命令 | `FrameObservation.headingSource` 与 `rejection` 仍有策略白名单。增加策略时保留旧枚举序号，明确朝向来源、单标签质量与新设备的误差权重。两台设备分别校时，不能假定会同时曝光 |
| 仿真和回放 | 回放能恢复统一记录，重算筛选与融合。用同一组观测可以测试不同读取端 | `VisionIOPhotonVisionSim` 目前将所有相机当 PhotonVision。须明确哪些设备有仿真支持。回放解算后的帧不能检验 Limelight 的原始网络数据解析 |

### 如何判断朝向能否独立使用

[Limelight 的网络字段](https://docs.limelightvision.io/docs/docs-limelight/apis/complete-networktables-api)提供蓝方整车位姿、总延迟、标签数和平均距离。[MegaTag2 说明](https://docs.limelightvision.io/docs/docs-limelight/pipeline-apriltag/apriltag-robot-localization-megatag2)要求已知机器人朝向。例如用机器人自己的 30° 朝向辅助计算，返回的 30° 不能再当成第二次测量。即使看见三个标签，也应归为 `ASSISTED`，只修正平移。若要独立确认，再评估[原始 MegaTag](https://docs.limelightvision.io/docs/docs-limelight/pipeline-apriltag/apriltag-robot-localization)的独立多标签结果，先做实测。每台相机每次曝光只交付一个解。

与[三队的实现对照](../20261205-vision-constrained-pnp/research.md#2-三队参考源码)一致，本次复核了 [1678 的朝向输入](https://github.com/frc1678/C2026-Public/blob/0f403dd8f3ad1f7d0dbe0c1bd23b24c210f41677/src/main/java/frc/lib/io/vision/limelight/AprilTagLimelightCameraIO.java#L24-L49)、[2910 的辅助解](https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/subsystems/vision/VisionIOLimelight.java#L162-L197)和 [254 对同一张图择一使用](https://github.com/Team254/FRC-2025-Public/blob/ae1aa582b1cadb8462e6cb90718880d11a8f42b1/src/main/java/com/team254/frc2025/subsystems/vision/VisionSubsystem.java#L177-L214)。借鉴设备各自转换、同一帧择一交付的做法，保留本项目的底盘融合和确认条件。暂不引入通用求解器接口。

## r5 从设备到通用观测

这里保留方案比较。r5 的手动读取数组方案没有实施，整帧读取和仿真均采用 [r6](#r6-官方整帧与仿真) 的官方 SDK。

### 本仓库 90e6f5f

`Robot.configsFor` 已经选好设备清单，`VisionAssembly.ioFor` 的实车分支又由 `VisionIOCombatA.buildCameras` 重选配置并将每个条目创建成 `PhotonCamera`。B 共用 A 的建机方法，仿真也把整个清单传给 `VisionIOPhotonVisionSim.createCameraSims`。移除重复选择，保留模式与装配职责。

`FrameObservation.headingSource`、`rejection` 根据方法白名单决定能否确认、哪些解跳过单标签歧义检查。新厂商无法只添加 IO 而保持现有语义。`VisionIOGroup.updateInputs` 已能组合多路并偏移相机索引，`DrivePoseEstimator` 已经只需要位姿、时刻、误差、航向来源和逻辑名。保留这两个边界。

### 三队实现

| 代码 | 观察与取舍 |
| --- | --- |
| [1678 0f403dd · CameraIO.getLastEstimates](https://github.com/frc1678/C2026-Public/blob/0f403dd8f3ad1f7d0dbe0c1bd23b24c210f41677/src/main/java/frc/lib/io/vision/CameraIO.java) 和同目录 `photon/`、`limelight/` | 不同实现交付共同的估计类型。采用按设备隔离的目录与共同结果。当前模块只做定位，不引入多种管线和道具接口 |
| [2910 921c85b · VisionIO.VisionIOInputs](https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/subsystems/vision/VisionIO.java) | 读取端输出几何量和位置。沿用输入可记录的做法。公共接口不暴露 `getLimelightName` 等设备专用方法 |
| [254 ae1aa58 · VisionIO.CameraInputs](https://github.com/Team254/FRC-2025-Public/blob/ae1aa582b1cadb8462e6cb90718880d11a8f42b1/src/main/java/com/team254/frc2025/subsystems/vision/VisionIO.java) 和 [VisionSubsystem.processCamera](https://github.com/Team254/FRC-2025-Public/blob/ae1aa582b1cadb8462e6cb90718880d11a8f42b1/src/main/java/com/team254/frc2025/subsystems/vision/VisionSubsystem.java#L177-L214) | 同一相机有多个候选解，最终只选一次。保留每次曝光只交一个解的原则。本项目在设备 IO 内选解，避免通用输入固定两台相机或带有 MegaTag 字段 |

### 接口依据

- [Limelight NT 接口](https://docs.limelightvision.io/docs/docs-limelight/apis/complete-networktables-api)和[官方 Java 读取示例](https://github.com/LimelightVision/limelightlib-wpijava/blob/main/LimelightHelpers.java#L858-L896)给出蓝方整车位姿、延迟、标签数、平均距离、每个标签的附加字段和心跳。读取一个带时间戳的包以免多主题错配。传回的已经是整车位置，安装外参在设备侧生效。
- 所用 WPILib `ntcore-java 2027.0.0-alpha-8` 源码 `org/wpilib/networktables/TimestampedDoubleArray.java` 指定本地时间为纳秒，`DoubleArraySubscriber.readQueue` 返回带时间的样本。旧 Java 示例按微秒换算，本项目应使用纳秒。无需引入旧版 LimelightHelpers 或额外依赖。
- AdvantageKit `akit-java 27.0.0-alpha-7` 的 `LogTable.get(String)` 可区分键缺失与空数组，`get(String, R...)` 可按记录类读取结构数组。现有生成的 `VisionIOInputsAutoLogged.fromLog` 恢复同名字段。采用新键与旧版入口，避免改变旧结构体的字节解释。
- [MegaTag2 文档](https://docs.limelightvision.io/docs/docs-limelight/pipeline-apriltag/apriltag-robot-localization-megatag2)要求已知朝向。先覆盖只读的 [MegaTag1](https://docs.limelightvision.io/docs/docs-limelight/pipeline-apriltag/apriltag-robot-localization)，避免在未明确外部或内置 IMU 工作方式时增加朝向写入。将来如接入依赖机器人朝向的解，可直接表达只修正位置。


## r6 官方整帧与仿真

[LimelightVision/limelightlib-public 71416e8](https://github.com/LimelightVision/limelightlib-public/commit/71416e81255fd72a2e7be954746cbcd9f23b63b4) 发布的 2027.1.9-alpha7 Java 源包中，`com/limelightvision/Limelight.java` 的 `readResultsQueue` 排空并解码完整帧。只读取已接受的位姿会丢失无解、拒绝和显示证据。`LimelightResults.java` 有蓝方 MT1 整车位姿、接收秒、两段延迟和原始标签。`sim/LimelightSim.java` 通过同一 results_msgpack 发布模拟结果，支持 AprilTag 管线、注入地图和安装位姿。使用原版库替代 r5 数组解析，避免再维护一份协议。仿真误差模型不能证明实机精度。项目 GradleRIO alpha-8 的其他 vendordep 也标记为 2027_alpha7，仍需以编译和运行验证兼容性。

同版 `Limelight.java` 的 `readResultsQueue` 为每一帧设置接收时的健康状态。`LimelightResults.hasTarget()` 同时检查新鲜度、解码和有效目标。官方位姿读取逻辑在 `Limelight.java` 第 620–625 行明确把 `Pose3d.ZERO` 视为缺失。适配器沿用该约定，避免只收到标签信息就把场地原点交给底盘。原版依赖已通过本项目桌面编译、读取和混合仿真，证据见[报告](report.md)。

## r7 视觉修正和对位许可

本仓库 `0b4a39b`，`DrivePoseEstimator.addVisionObservation` 在曝光有有效历史且未早于重置时处理合格帧。`FieldPoseConfirmation.observe` 在已确认时直接返回 `FUSE_ONLY`。尚未确认时，超出容差会中断确认累计，`fuseExposure` 仍做加权修正。历史是拍照时存下的融合估计，已经包含之前的视觉修正。位置和角度容差没有控制视觉权重。无历史、重置前曝光、无效帧与单纯位置差距是不同情况。

从 [r6 实测](report.md#r6-混接两种相机)的两个单标签启动日志，按首次接受到首次确认的时间段对齐 Measurements、AcceptedVision、FusedPose、GroundTruth 和 Precise。两次均静止在 X=12.5 m。仅统计进入底盘的帧，未计入超前的首张照片。

| 运行 | 第 15 帧时曝光跨度 | 相机 X | 融合 X | 放行时融合 X |
| --- | ---: | ---: | ---: | ---: |
| teleop-669c1169 | 0.8361 s | 12.5001 m | 11.5228 m | 12.4966 m |
| teleop-c75c5bf2 | 0.8362 s | 12.5001 m | 11.5249 m | 12.4966 m |

两次第 15 帧均未放行，第 49 帧放行。仅靠持续时间与帧数放行，可能让对位用到偏差近 1 m 的估计。这是静止冷启动的证据，不能据此确定碰撞时的最佳权重。真实设备还可能因外参或标签地图错误产生稳定偏差。

`VisionLogInputs` 只为缺少 Measurements 的旧输入恢复旧帧。开题前没有此需求。参考同版本 `Drive.java` 和 `Elevator.java` 直接使用各自的自动记录类，避免新增层次。r6 的历史验证仍见原报告。

## r8 单帧质量证据

- 本仓库 `0e44bee` 的 `limelight/LimelightFrameAdapter.readMegaTagPose` 已将有效多标签交为 `MULTI_TAG`。单标签只有普通和拒绝两档。`photon/PhotonFrameAdapter.qualifies` 中的面积、距离、角点和贴地检查可以复用。底盘的 `FieldPoseConfirmation` 与 `VisionConvergence` 已按能力处理两类持续确认，支持混合来源。保留 [r7 的偏差对照](#r7-视觉修正和对位许可)和 r3 对 6766、254、6328 等队独立航向的比较。训练初值来自本项目，不能推断为其他团队或厂商的推荐阈值。
- [LimelightVision/limelightlib-public 71416e8](https://github.com/LimelightVision/limelightlib-public/commit/71416e81255fd72a2e7be954746cbcd9f23b63b4) 的 2027.1.9-alpha7 Java 源包，`com/limelightvision/ResultsDecoder.java` 读取 `ambig`、`ta`、`pts`。`FiducialTarget` 和 `LimelightTarget` 提供歧义、百分比面积、像素角点。只使用同一包的数据。SDK 的歧义是普通 double，没有单独的字段存在标识，缺失与真实的零不能仅凭该数值区分。接实机时应核对固件和输出。
- 同版 `sim/SimPipeline.java` 的 `send_corners` 默认关闭。`sim/LimelightSim.java` 的 `withPipeline` 接受 `PipelineConfiguration.fromString`，启用后才写四个像素点，关闭时写空数组。应显式配置虚拟相机，同时覆盖缺角点的降级。相机切勿因上一帧完整就给下一帧补齐。
- [官方相机坐标约定](https://docs.limelightvision.io/docs/docs-limelight/pipeline-apriltag/apriltag-coordinate-systems)中相机光轴和 WPILib 机器人坐标的前向轴不同。选用已转换的 WPILib 蓝方位姿和共享场地检查标签相对镜头的方向，避免混用坐标系。相机安装变换只用于这个检查。
