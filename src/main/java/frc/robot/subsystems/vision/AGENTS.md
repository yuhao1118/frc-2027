# 视觉 IO 规则

`Vision`（`subsystems/vision/`）管理多相机。IO 层（`VisionIO`）负责读取设备并将各自的解算结果转换为统一观测。底盘在主线程完成融合。`Vision.updateInputs()` 记录一次输入，然后用同一时刻依次调用 `aprilTagDetector.update(inputs, now)`、`drive.publishState()`，再按镜头调用 `ObjectDetector.update(inputs, now)`。无新帧仍要发布本拍位姿并检查旧观测的有效期。

## 增加一台相机

从 [VisionConfig](VisionConfig.java) 所选车辆的相机清单开始。默认 A/B 各三台 PhotonVision。逻辑名用于日志与逐相机去重，同一厂商的设备名用于连接，两个范围内都不允许重名。[VisionAssembly](VisionAssembly.java) 负责创建各厂商 IO。加同型号相机只改配置，不改容器、筛选或底盘。

例如在 `VisionConfig` 的清单里增加一台后置 Limelight，设备名是 `limelight-rear`，日志里叫 `rear-ll`。下例安装位置仅供演示。实车要在设备上设置同一份相机安装位置、与当前场地中心坐标一致的地图并开启 AprilTag 定位。确认 SDK 与固件匹配，按镜头标定误差参数。要靠单张标签完成首次定位，还需在设备管线开启角点输出，核对同一帧返回四个像素角点、歧义和画面占比。

```java
new Camera("rear-ll", Backend.LIMELIGHT, "limelight-rear",
    new Transform3d(-.25, 0, .5, new Rotation3d(0, 0, Math.PI)))
```

## IO 的职责

- 真实与仿真复用同一读取端。每台相机排空一次原始队列，标签相机按 `toFrame` 获取本帧解和诊断名。每次曝光最多一个解，不在 IO 里按其他相机或历史观测筛选。无解仍记录时刻、序号和原因。
- [AprilTagDetectionFrame](../../lib/vision/AprilTagDetectionFrame.java) 保存相机索引、时间、[解算结果](../../lib/vision/AprilTagSolution.java)和[误差参数](../../lib/vision/AprilTagNoise.java)。厂商方法名同序单独记录，公共层只读解算状态、航向来源和几何量。已知且不重复的参与标签由适配器按同一场地集合检查。
- `Logger.processInputs` 记录后，[AprilTagDetector](AprilTagDetector.java) 在主线程做标签帧筛选。合格帧翻译成 `VisionObservation`（相机厂商无关，定义在本包）。按曝光时刻排序，同一时刻按相机逻辑名排序，逐相机去重。本批曝光时刻完全相同的合格观测一起送给底盘，不跨周期等待。
- 同一次设备读取取最后一帧的有效场地 Tag ID，去重排序后记录 `tagIds` / `tagCameraIndices`。无新帧保持快照，空帧或断连清空；组合 IO 按 cameraOffset 偏移索引。`AprilTagDetector` 使用 RobotContainer 经 FieldAssembly 创建的同一原生 `Field`，每周期输出 `Vision/<逻辑名>/TagPoses: Pose3d[]`，即使观测被拒绝也能显示检测标签。空输出清除旧线；显示只用记录输入，不反读 NT。
- 使用 `VisionIOInputsAutoLogged` 记录和恢复当前输入，回放不创建设备。赛季开题前只维护当前视觉格式。改动结构时同步[日志契约](../../../../../../../docs/reference/logging.md)、`scripts/wpilog_query.py` 与当前格式的回放测试。
- 视觉不封装或加载场地，不修改共享布局原点；布局选择、尺寸、标签集合、边界查询与联盟变换在 `field/` 维护，场地是所有运行模式的必需配置。

## 物体检测

- 训练场 `pathfind-auto -Pcondition=avoid` 额外安装一台水平、无横滚的前视 PhotonVision。A/B 默认不装。实车要在 `VisionConfig.Camera` 中为独立设备指定 `Detection`，核对模型类别、整圈保险杠框中心高度、机位、置信度和量程。任意整车框不能套用保险杠高度。
- [VisionIOPhotonVision](photon/VisionIOPhotonVision.java) 取最近 32 次曝光。检测镜头每个框写一条 [RobotDetectionFrame](../../lib/vision/RobotDetectionFrame.java)，同曝光多框共享相机、序号和曝光时间。空帧的类别为 −1。无新帧交付空数组。物体帧不进入标签定位、确认或健康统计。
- [ObjectDetector](ObjectDetector.java) 用 `PoseState.getPoseAt` 取曝光时的本车位姿，按[坐标约定](../../../../../../../docs/reference/coordinates-config.md)测距和投影。训练时取类别 0、置信度 ≥ 0.5、离地 0.1143 m、水平距离 1–5 m。每拍把最新有效曝光的全部中心交给 [ObstacleState](../../robotstate/ObstacleState.java)。空帧、重复、乱序不续期，曝光超过 150 ms、断连、无精定位或重置后原历史失效时清空。导航桥接层每拍按车身尺寸扩框，所有查询共享本场占用。
- `RobotContainer.create` 在装配时传入两个状态的接收方法。每个物体检测器只发布 [ObjectObservation](../../lib/vision/ObjectObservation.java)，包含曝光时刻和同帧场地中心。车辆和地面道具各可有一台独立镜头。通过 `withDetection(target, parameters)` 选择 `Target.ROBOT` 或 `Target.GAME_PIECE`，并传入该模型的五项标定参数。两种模型都可能返回类别 0，先按相机索引分流。原 `RobotDetectionFrame` 和 `Vision/Frames/RobotDetections` 保持记录两种原始框，不重复排空队列。
- 训练镜头由 [CombatASimulation](../../../../../../../simulation/robots/combat-a/java/combata/CombatASimulation.java) 按工况选择。`pathfind-cycle` 的 `pickup` 和 `pickup-lost` 启用水平的 `fuel-front`（前伸 0.25 m、高 0.32 m）。模拟 2026 Fuel 地面球心高 0.075 m，类别 0、置信度 ≥ 0.5，镜头到球心水平距离 0.45–2.5 m。实机应部署匹配的模型并实测外参。仅最新一次曝光的球心进入道具状态，空曝光立即撤销，无新曝光最多保留 150 ms。失去精定位、历史或连接立即清空。
- REPLAY 从 `Vision/RobotCamera`、`Vision/FuelCamera` 和 `Vision/Frames` 恢复配置和帧。用 `ObjectDetectorTest`、`MixedVisionTest` 和[视觉绕行](../../../../../../../docs/reference/verification-scenarios.md#动态寻路)检查离轴测距、失效和实车读端。

## 求解约定

### 两种相机如何判断优质单标签

两家适配器先核对整帧只有一个检测目标，标签 ID 已知，目标在镜头前方，位姿由视觉独立解出。再按 [SingleTagQuality](SingleTagQuality.java) 检查同一帧的证据。角点和面积不能用上一帧或显示快照补齐。

| 证据 | 训练初值 |
| --- | --- |
| 图像 | 四个有限角点依次组成凸四边形，标签占整幅画面 0.20% 至 100% |
| 歧义和距离 | 歧义在 [0, 0.10]，相机到标签的距离大于 0 且不超过 2.5 m |
| 整车姿态 | 有限、在场内，高度绝对值 ≤ 0.20 m，横滚和俯仰绝对值各 ≤ 15° |

普通可靠独立解和优质独立解都能修正位置和朝向。只有优质单标签和合格多标签能累计首次确认。持续时间和误差由[底盘](../drive/AGENTS.md)判断。

### PhotonVision

标签相机从 `VisionIOPhotonVision.updateInputs` 进入 [PhotonFrameAdapter.toFrame](photon/PhotonFrameAdapter.java) → `solvePose`。每台相机有自己的解算器。实车和仿真共用同一实现，每张图按以下顺序选择一个结果。

1. 优先用相机的 `MULTITAG` 联合解。它有独立航向，至少两个有效标签才有多标签确认资格。
2. 无联合解时，从场内已知 ID 里选出歧义有限非负、位姿有限的单标签初值。优先低歧义，平手取较小 ID。整帧只有一个目标且通过共同的质量检查时，调用 `estimateConstrainedSolvepnpPose` 自由求航向（`headingFree=true`，权重 0）。用同帧 PnP 填写库需要的航向样本，不能借底盘的历史航向。结果为 `FREE_HEADING_SINGLE_TAG`。没有内参、解算失败或结果与初值不一致时，保留该目标的 `QUALIFIED_SINGLE_TAG_PNP`。两者都可以独立纠正航向并累计确认。
3. 其他帧仍可用已知目标的四个有限角点、内参、同帧初值和曝光时刻的历史航向求 `CONSTRAINED`。即使多目标参与，它仍只修正平移。保留初值的原始歧义，不因其较高拒绝成功的历史约束解。
4. 普通约束解不可用时，歧义 ≤ 0.20 的可靠初值回退为 `SINGLE_TAG_PNP`。它独立修正位置和朝向，不能累计确认。再退一级，有历史航向与合格几何时使用 `HEADING_ASSISTED_SINGLE_TAG`，只修正平移。其余交付 `NO_SOLUTION` 供上层拒绝。

初值和自由解都要符合共同的整车姿态要求。自由解与同帧初值的平移和最短航向差分别不超过 15 cm、5°。保留原始 `poseAmbiguity`，-1、NaN、Infinity 都不能用作初值。

- 单位：相机外参用 m / rad；Pigeon 安装角用**度**。不要混用。
- 内参供应：`VisionIOPhotonVision.readCalibration` 从相机取得矩阵和畸变系数，交给 `PhotonFrameAdapter`；SIM 读取端复用同一构造。第一帧 NT 未发布时返回 empty，跳过 Constrained 并回退，不抛异常。不新增 `CalibrationPresent` 诊断字段。

### Limelight

[VisionIOLimelight](limelight/VisionIOLimelight.java) 调用 `readResultsQueue`，无解也记录该帧的时间和状态。连接取最近接收时间和 SDK 超时，空画面仍可在线。仅用同帧中标为 `fielded` 的目标核对参与数，显示可以包含未参与求解的已知目标。

[LimelightFrameAdapter.toFrame](limelight/LimelightFrameAdapter.java) 用接收时间减两段延迟得到曝光时间。例如 2 s 收到的帧拍摄耗时 10 ms、处理耗时 50 ms，曝光为 1.94 s。`hasTarget()` 为假或 `reportedTagCount` 为零就记为 `NO_SOLUTION`。只读 MegaTag1 的场心位姿 `robotPoseMT1`，原点朝蓝方的零位姿有效。若设备上报有效标签却省略了位姿，驱动也可能给出零值，实车接入须核对完整帧。非有限位姿由 `AprilTagDetector` 拒绝。单标签时只用安装变换和地图检查目标是否在镜头前方。真实读取端不发送配置或朝向，不接入 MegaTag2。

| 同一份有效 MegaTag1 结果 | `solution.headingSource` | 首次确认 |
| --- | --- | --- |
| 至少两枚不同的已知标签参与，数量与上报一致 | `MULTI_TAG` | 可以，无需单标签角点 |
| 只有一枚标签，满足共同的优质单标签要求 | `QUALIFIED_SINGLE_TAG` | 可以按单标签累计 |
| 一个参与标签，歧义在 [0, 0.20]，未满足优质要求，例如没开角点输出 | `SINGLE_TAG` | 仅融合，不能累计 |

若单标签歧义无效或超出普通范围，拒绝该解。日志里的方法名都是 `MEGATAG1`，请从 `Vision/Frames/Measurements` 的航向来源区分。回放沿用当时记录的资格。

## 仿真

[VisionAssembly](VisionAssembly.java) 按配置顺序创建 PhotonVision、Limelight 或混合读端。SIM 把同一台设备的端口交给 [InstalledCameras](../../../../../../../simulation/robots/combat-a/java/combata/installation/InstalledCameras.java)。一个队列只排空一次。索引取当批 `Cameras`，跨模式比较用逻辑名。

[PhotonVision](../../../../../../../simulation/devices/photonvision/PhotonCameraRig.java) 和 [Limelight](../../../../../../../simulation/devices/limelight/LimelightCameraRig.java) 读取同一时刻的车身三维位姿，分别按各自的曝光和延迟生成图像。Limelight 使用 Limelight 4 预设、场地中心坐标和实际安装位置。开启模拟管线的角点输出后生成 `results_msgpack`，读取端直接读取中心坐标位姿。仿真能验证接线和时序，实机误差需要另测。

### PhotonVision 的模拟场地

启动时用第一台相机调用官方投影以预热 OpenCV，接着为每台相机设置种子。预热帧不发布、不进入设备队列和定位器。

SIM 每周期用机身姿态调用 `VisionSystemSim.update`，由官方库处理曝光、延迟、投影和 NT。读取端复用 `VisionIOPhotonVision` 的 `getAllUnreadResults`，按镜头职责交给 `PhotonFrameAdapter` 或写入物体帧。模型和相机不能从 `FusedPose` 反推观测。

- NT 名称与读取端一致（带 `sim-<代号>-` 前缀隔离订阅生命周期），`inputs.cameras` 用逻辑名；所有 PhotonVision 镜头默认接入真实 PhotonCamera，断连由逐相机 `Connected` 展示，无人工跳过开关。
- 不自建历史缓冲、延迟队列或 `SensorFaults` 故障注入；官方 `SimCameraProperties` 默认设 60 ms 平均延迟、0 标准差。
- `VisionSystemSim-main/Sim Field` 显示官方 `Field2d`，相机列表只含本次到期曝光的镜头。各台曝光时刻可以不同。
- 模拟相机视频流（raw/processed）默认开启，供 AdvantageScope Camera Streams 查看画面与标签检测叠加；`-Dfrc.sim.vision.streams=false` 关闭以省 OpenCV 渲染开销。识别与定位共用 `FieldAssembly` 创建的布局。
- 重置定位不改机身或设备历史。在途帧仍能到达，重置前的曝光按估计器原有时间边界处理。REPLAY 由 `Logger.processInputs` 恢复原始帧，不创建相机。

### 单相机试验

用 `arena-optics` 复查实际安装偏差、遮挡与延迟抖动，用 `arena-vision` 用同一套直行响应比较原装、装偏和反向的融合结果。安装误差只影响成像。权重变化属于机器人配置。如需候选对照，在 [VisionConfig](VisionConfig.java) 改一台相机的基准值，重启后复核实际帧的标准差，其余镜头保持不变。比较完成后恢复基线。

所有相机按已选配置接入，Limelight 实车外参需与设备设置保持一致；逐相机 `Vision/<name>/Connected` 在 `Logger.processInputs` 后输出，`Vision/Healthy` 保留 0.5 s 内 Published 观测语义（Published ≠ Connected ≠ Accepted）。标签逐相机去重与乱序拒绝由 AprilTagDetector 执行，底盘检查重置与历史范围，按曝光时间累计持续一致的证据。融合与时间逻辑见 [底盘规则](../drive/AGENTS.md)的「位姿估计」，日志键见 `docs/reference/logging.md`。
