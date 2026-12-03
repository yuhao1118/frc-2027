# 视觉 IO 规则

`Vision`（`subsystems/vision/`）管理多相机。IO 层（`VisionIO`）只负责从设备取帧；融合在主线程的 `Localization` 里做，不在异步设备线程做。

## IO 的职责

- 取到**未去重、未过滤的完整帧**，原样保留曝光时刻、发布时刻、同步质量、标签数、求解类型和位姿，作为结构化 `FrameObservation` 经 `@AutoLog` 记录（不经 Gson）。标签 ID 合法性（已知且不重复）在 `Solver` 侧用场地布局校验，不合法的帧以 `tagCount=0` 交付。
- `Logger.processInputs` 记录后，`Vision` 在主线程做帧筛选和发布；融合交给 `Localization`。
- 同一次设备读取取最后一帧的有效场地 Tag ID，去重排序后记录 `tagIds` / `tagCameraIndices`。无新帧保持快照，空帧或断连清空；组合 IO 按 cameraOffset 偏移索引。`Vision` 使用 RobotContainer 经 FieldAssembly 创建的同一原生 `Field`，每周期输出 `Vision/<逻辑名>/TagPoses: Pose3d[]`，即使观测被拒绝也能显示检测标签。空输出清除旧线；显示只用记录输入，不反读 NT，不回填旧格式。
- 视觉不封装或加载场地，不修改共享布局原点；布局选择、尺寸、标签集合、边界查询与联盟变换在 `field/` 维护，场地是所有运行模式的必需配置。

## 求解约定

- 共用 `FrameObservation.Solver` 按质量优先选择，真实与仿真同一算法：
  1. 多标签联合解（`MULTITAG`），`independentHeading=true`。
  2. 无联合解时，选歧义最低且 ≤ 0.2 的合格单标签，用其完整 PnP 解反推三维位姿（`SINGLE_TAG_PNP`），不代入历史航向，`independentHeading=true`。质量判定与实际求解对应同一目标，不让库内部 `getBestTarget`/`LOWEST_AMBIGUITY` 另选标签。
  3. 完整单标签不可靠但目标几何与曝光时刻历史航向可用时，退到 `HEADING_ASSISTED_SINGLE_TAG`（`PNP_DISTANCE_TRIG_SOLVE`），`independentHeading=false`，仅融合平移。
  4. 否则保留无解帧（`NO_SOLUTION`，`tagCount=0`），由上层拒绝；不产生仅含历史航向的视觉帧。
- 保留原始 `poseAmbiguity`（-1 不变成 0）；`WeakSingleTag` 只约束旧 `LOWEST_AMBIGUITY`，可靠单标签与成功辅助解不被误拒。`LOWEST_AMBIGUITY` 仅旧日志回放保留，新求解器不再产生。多标签才能自动初始化位姿。
- 单位：相机外参用 m / rad；Pigeon 安装角用**度**。不要混用。

## 仿真

SIM 生产端（`VisionSimProducer`）从独立 `PhysicsWorld` 的曝光历史生成原始 `PhotonPipelineResult`，按延迟队列到期经 `submitProcessedFrame` 发布到 NT；读取端复用实车 `VisionIOPhotonVision`（`getAllUnreadResults` 加共用 `Solver`）。**不增加仿真专用解算入口，也不从 `FusedPose` 反向生成观测**（那是估计值，不是真值）。

- NT 名称与读取端一致（带 `sim-<代号>-` 前缀隔离订阅生命周期），`inputs.cameras` 用逻辑名；不提升实车 commissioning。
- 离群故障在传感器生成侧施加（偏移投影用的相机位置），`PhysicsWorld` 真值不变；不在读取后篡改 `FrameObservation`。
- 标准 `Field2d` 由 `VisionSystemSim` 提供，经 `update((Pose3d) null)` 刷新 apriltag 并通过 `Telemetry.log` 发布到 `VisionSystemSim-main/Sim Field`；空值分支不自动生成相机帧，避免与自有投影重复。对象（Robot、cameras、visibleTargetPoses）由生产端每周期更新；估计位置直接读 `Localization/FusedPose`，生产端没有估计显示依赖。三维识别线使用逐相机 TagPoses。
- 模拟相机视频流（raw/processed）默认开启，供 AdvantageScope Camera Streams 查看画面与标签检测叠加；`-Dfrc.sim.vision.streams=false` 关闭以省 OpenCV 渲染开销。识别与定位共用 `FieldAssembly` 创建的布局。

每个相机独立 commissioning，名称与外参由选中的 Java Config 决定。逐相机去重与乱序拒绝统一由 Vision 执行，Localization 只保留 reset/history 时间边界。融合与时间逻辑见 `localization/AGENTS.md`，日志键见 `docs/reference/logging.md`。
