# 视觉 IO 规则

`Vision`（`subsystems/vision/`）管理多相机。IO 层（`VisionIO`）只负责从设备取帧；融合在主线程由底盘的位姿估计器完成，不在异步设备线程做。`Vision` 持有 `Drive`，按曝光时刻分组调用 `Drive.addVisionObservation`。

## IO 的职责

- 取到**未去重、未过滤的完整帧**，原样保留曝光时刻、发布时刻、同步质量、标签数、求解类型和位姿，作为结构化 `FrameObservation` 经 `@AutoLog` 记录（不经 Gson）。标签 ID 合法性（已知且不重复）在 `PhotonFrameSolver` 侧用场地布局校验，不合法的帧以 `tagCount=0` 交付。
- `Logger.processInputs` 记录后，`Vision` 在主线程做帧筛选；合格帧翻译成 `VisionObservation`（相机厂商无关，定义在本包）。按曝光时刻排序，同一时刻按相机逻辑名排序，逐相机去重。本批曝光时刻完全相同的合格观测一起送给底盘，不跨周期等待。
- 同一次设备读取取最后一帧的有效场地 Tag ID，去重排序后记录 `tagIds` / `tagCameraIndices`。无新帧保持快照，空帧或断连清空；组合 IO 按 cameraOffset 偏移索引。`Vision` 使用 RobotContainer 经 FieldAssembly 创建的同一原生 `Field`，每周期输出 `Vision/<逻辑名>/TagPoses: Pose3d[]`，即使观测被拒绝也能显示检测标签。空输出清除旧线；显示只用记录输入，不反读 NT，不回填旧格式。
- 视觉不封装或加载场地，不修改共享布局原点；布局选择、尺寸、标签集合、边界查询与联盟变换在 `field/` 维护，场地是所有运行模式的必需配置。

## 求解约定

从 `VisionIOPhotonVision.updateInputs` 进入 `PhotonFrameSolver.solve`。每台相机有自己的解算器。实车和仿真共用同一实现，每张图按以下顺序选择一个结果。

1. 优先用相机的 `MULTITAG` 联合解。它有独立航向，至少两个有效标签才有多标签确认资格。
2. 无联合解时，从场内已知 ID 里选出歧义有限非负、位姿有限的单标签初值。优先低歧义，平手取较小 ID。整帧只有一个目标且通过下述质量检查时，调用 `estimateConstrainedSolvepnpPose` 自由求航向（`headingFree=true`，权重 0）。用同帧 PnP 填写库需要的航向样本，不能借底盘的历史航向。结果为 `FREE_HEADING_SINGLE_TAG`。没有内参、解算失败或结果与初值不一致时，保留该目标的 `QUALIFIED_SINGLE_TAG_PNP`。两者都可以独立纠正航向并累计确认。
3. 其他帧仍可用已知目标的四个有限角点、内参、同帧初值和曝光时刻的历史航向求 `CONSTRAINED`。即使多目标参与，它仍只修正平移。保留初值的原始歧义，不因其较高拒绝成功的历史约束解。
4. 普通约束解不可用时，歧义 ≤ 0.20 的可靠初值回退为 `SINGLE_TAG_PNP`。它独立修正位置和朝向，不能累计确认。再退一级，有历史航向与合格几何时使用 `HEADING_ASSISTED_SINGLE_TAG`，只修正平移。其余交付 `NO_SOLUTION` 供上层拒绝。

优质单标签需要四个有限角点按顺序组成凸四边形，歧义在 [0, 0.10]，面积占画面至少 0.20%，目标在相机前方且距离 ≤ 2.5 m。初值和自由解须有限、在场内，高度绝对值 ≤ 0.20 m，横滚、俯仰绝对值各 ≤ 15°。自由解与同帧初值的平移和最短航向差分别不超过 15 cm、5°。这些是训练初值。

求解类型写在本次曝光的 `FrameObservation` 里。枚举只在末尾追加，`LOWEST_AMBIGUITY` 仅供回放。旧记录缺少单标签质量证据，不能根据最近的检测快照补齐。保留原始 `poseAmbiguity`，-1、NaN、Infinity 都不能用作初值。

- 单位：相机外参用 m / rad；Pigeon 安装角用**度**。不要混用。
- 内参供应：`VisionIOPhotonVision.readCalibration` 从相机取得矩阵和畸变系数，交给 `PhotonFrameSolver`；SIM 读取端复用同一构造。第一帧 NT 未发布时返回 empty，跳过 Constrained 并回退，不抛异常。不新增 `CalibrationPresent` 诊断字段。

## 仿真

SIM 生产端（`VisionSimProducer`）每周期向官方 `VisionSystemSim.update` 提供当前模型位姿（由 `DriveIOSim.modelPose()` 供应），由官方处理曝光/延迟（固定 60 ms）/投影/NT；读取端复用实车 `VisionIOPhotonVision`（`getAllUnreadResults` 加共用 `PhotonFrameSolver`）。**不增加仿真专用解算入口，也不从 `FusedPose` 反向生成观测**（那是估计值，不是真值）。

- NT 名称与读取端一致（带 `sim-<代号>-` 前缀隔离订阅生命周期），`inputs.cameras` 用逻辑名；所有配置相机默认接入真实 PhotonCamera，断连由逐相机 `Connected` 展示，无人工跳过开关。
- 不自建历史缓冲、延迟队列或 `SensorFaults` 故障注入；官方 `SimCameraProperties` 设固定 60 ms 平均延迟、0 标准差。
- 标准 `Field2d` 由 `VisionSystemSim` 提供，每周期 `system.update(modelPose.get())` 提供当前模型位姿，官方执行投影/曝光/延迟/Telemetry 并发布到 `VisionSystemSim-main/Sim Field`，无自有投影。`cameras` 只保存本轮 `consumeNextEntryTime` 到期曝光的相机位姿（三台 30 Hz 相机错开曝光，10 ms 主周期显示 1–2 台）。对象（Robot、cameras、visibleTargetPoses）由官方每周期更新；估计位置直接读 `RobotState/Pose/FusedPose`，生产端没有估计显示依赖。三维识别线使用逐相机 TagPoses。
- 模拟相机视频流（raw/processed）默认开启，供 AdvantageScope Camera Streams 查看画面与标签检测叠加；`-Dfrc.sim.vision.streams=false` 关闭以省 OpenCV 渲染开销。识别与定位共用 `FieldAssembly` 创建的布局。
- 模型被搬动后（`DriveIOSim.resetPose`，`placements` 计数递增），生产端在「帧周期 + 平均延迟」这段时间内丢弃已发布帧：按旧位置渲染、仍在延迟队列里的帧不进入定位，相当于摆放之后视觉重新出图。

所有配置相机名称与外参由选中的 Java Config 决定，默认全部接入；逐相机 `Vision/<name>/Connected` 在 `Logger.processInputs` 后输出，`Vision/Healthy` 保留 0.5 s 内 Published 观测语义（Published ≠ Connected ≠ Accepted）。逐相机去重与乱序拒绝统一由 Vision 执行，底盘检查重置与历史范围，按曝光时间累计持续一致的证据。融合与时间逻辑见 [底盘规则](../drive/AGENTS.md)的「位姿估计」，日志键见 `docs/reference/logging.md`。
