# 视觉 IO 规则

`Vision`（`subsystems/vision/`）管理多相机。IO 层（`VisionIO`）只负责从设备取帧；融合在主线程的 `Localization` 里做，不在异步设备线程做。`Localization` 由容器创建后注入 `Vision`。

## IO 的职责

- 取到**未去重、未过滤的完整帧**，原样保留曝光时刻、发布时刻、同步质量、标签数、求解类型和位姿，作为结构化 `FrameObservation` 经 `@AutoLog` 记录（不经 Gson）。标签 ID 合法性（已知且不重复）在 `Solver` 侧用场地布局校验，不合法的帧以 `tagCount=0` 交付。
- `Logger.processInputs` 记录后，`Vision` 在主线程做帧筛选；合格帧翻译成 `VisionObservation`（相机厂商无关，定义在本包）后调用 `Localization.addVisionObservation` 直接送入定位器，融合在 `Localization` 里完成。
- 同一次设备读取取最后一帧的有效场地 Tag ID，去重排序后记录 `tagIds` / `tagCameraIndices`。无新帧保持快照，空帧或断连清空；组合 IO 按 cameraOffset 偏移索引。`Vision` 使用 RobotContainer 经 FieldAssembly 创建的同一原生 `Field`，每周期输出 `Vision/<逻辑名>/TagPoses: Pose3d[]`，即使观测被拒绝也能显示检测标签。空输出清除旧线；显示只用记录输入，不反读 NT，不回填旧格式。
- 视觉不封装或加载场地，不修改共享布局原点；布局选择、尺寸、标签集合、边界查询与联盟变换在 `field/` 维护，场地是所有运行模式的必需配置。

## 求解约定

- 共用 `FrameObservation.Solver` 按质量优先选择，真实与仿真同一算法：
  1. 多标签联合解（`MULTITAG`），`independentHeading=true`，不被 Constrained 覆盖。
  2. 无联合解时尝试 Constrained 地面约束解（`CONSTRAINED`），`headingFree=false`、`independentHeading=false`；种子来自同帧已知单 Tag PnP（先筛有效有限非负歧义 + 有限 Pose，再按歧义最低/Tag ID 升序），曝光航向注入后调用 `estimateConstrainedSolvepnpPose`。成功帧保留 seed Tag 原始 ambiguity；高歧义 seed 成功帧经 `rejection()` 的 `WeakSingleTag` 例外不被误拒。Constrained empty + 可靠 seed 回退 `SINGLE_TAG_PNP`；empty + 高歧义 seed 不当合格观测。缺内参/缺曝光航向/无已知 Tag/角点非 4 或非有限/无 seed 时跳过 Constrained。
  3. Constrained 跳过或 empty 时，选歧义最低且 ≤ 0.2 的合格单标签，用其完整 PnP 解反推三维位姿（`SINGLE_TAG_PNP`），不代入历史航向，`independentHeading=true`。质量判定与实际求解对应同一目标，不让库内部 `getBestTarget`/`LOWEST_AMBIGUITY` 另选标签。
  4. 完整单标签不可靠但目标几何与曝光时刻历史航向可用时，退到 `HEADING_ASSISTED_SINGLE_TAG`（`PNP_DISTANCE_TRIG_SOLVE`），`independentHeading=false`，仅融合平移。
  5. 否则保留无解帧（`NO_SOLUTION`，`tagCount=0`），由上层拒绝；不产生仅含历史航向的视觉帧。
- 保留原始 `poseAmbiguity`（-1 不变成 0，NaN/Infinity 不进入 seed 候选）；`WeakSingleTag` 只约束旧 `LOWEST_AMBIGUITY`，可靠单标签、成功辅助解与 CONSTRAINED 帧不被误拒。`LOWEST_AMBIGUITY` 仅旧日志回放保留，新求解器不再产生。多标签才能自动初始化位姿。
- 单位：相机外参用 m / rad；Pigeon 安装角用**度**。不要混用。
- 内参供应：`Solver` 构造增加 `Supplier<Optional<CameraCalibration>> calibration`，由 `VisionIOPhotonVision` 经 `camera.getCameraMatrix()/getDistCoeffs()` 读取；SIM 读取端复用同一构造。第一帧 NT 未发布时返回 empty，跳过 Constrained 并回退，不抛异常。不新增 `CalibrationPresent` 诊断字段。

## 仿真

SIM 生产端（`VisionSimProducer`）每周期向官方 `VisionSystemSim.update` 提供当前模型位姿（由 `DriveIOSim.modelPose()` 供应），由官方处理曝光/延迟（固定 60 ms）/投影/NT；读取端复用实车 `VisionIOPhotonVision`（`getAllUnreadResults` 加共用 `Solver`）。**不增加仿真专用解算入口，也不从 `FusedPose` 反向生成观测**（那是估计值，不是真值）。

- NT 名称与读取端一致（带 `sim-<代号>-` 前缀隔离订阅生命周期），`inputs.cameras` 用逻辑名；所有配置相机默认接入真实 PhotonCamera，断连由逐相机 `Connected` 展示，无人工跳过开关。
- 不自建历史缓冲、延迟队列或 `SensorFaults` 故障注入；官方 `SimCameraProperties` 设固定 60 ms 平均延迟、0 标准差。
- 标准 `Field2d` 由 `VisionSystemSim` 提供，每周期 `system.update(modelPose.get())` 提供当前模型位姿，官方执行投影/曝光/延迟/Telemetry 并发布到 `VisionSystemSim-main/Sim Field`，无自有投影。`cameras` 只保存本轮 `consumeNextEntryTime` 到期曝光的相机位姿（三台 30 Hz 相机错开曝光，10 ms 主周期显示 1–2 台）。对象（Robot、cameras、visibleTargetPoses）由官方每周期更新；估计位置直接读 `Localization/FusedPose`，生产端没有估计显示依赖。三维识别线使用逐相机 TagPoses。
- 模拟相机视频流（raw/processed）默认开启，供 AdvantageScope Camera Streams 查看画面与标签检测叠加；`-Dfrc.sim.vision.streams=false` 关闭以省 OpenCV 渲染开销。识别与定位共用 `FieldAssembly` 创建的布局。
- 模型被搬动后（`DriveIOSim.resetPose`，`placements` 计数递增），生产端在「帧周期 + 平均延迟」这段时间内丢弃已发布帧：按旧位置渲染、仍在延迟队列里的帧不进入定位，相当于摆放之后视觉重新出图。

所有配置相机名称与外参由选中的 Java Config 决定，默认全部接入；逐相机 `Vision/<name>/Connected` 在 `Logger.processInputs` 后输出，`Vision/Healthy` 保留 0.5 s 内 Published 观测语义（Published ≠ Connected ≠ Accepted）。逐相机去重与乱序拒绝统一由 Vision 执行，Localization 只保留 reset/history 时间边界。融合与时间逻辑见 `localization/AGENTS.md`，日志键见 `docs/reference/logging.md`。
