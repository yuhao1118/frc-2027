# 视觉 IO 规则

`Vision`（`subsystems/vision/`）管理多相机。IO 层（`VisionIO`）只负责从设备取帧；融合在主线程的 `Localization` 里做，不在异步设备线程做。

## IO 的职责

- 取到**未去重、未过滤的完整帧**，原样保留曝光时刻、发布时刻、同步质量、标签数、求解类型和位姿，作为结构化 `FrameObservation` 经 `@AutoLog` 记录（不经 Gson）。标签 ID 合法性（已知且不重复）在 `Solver` 侧用场地布局校验，不合法的帧以 `tagCount=0` 交付。
- `Logger.processInputs` 记录后，`Vision` 在主线程做帧筛选和发布；融合交给 `Localization`。

## 求解约定

- PhotonVision 优先 MultiTag；缺少多标签时用历史 IMU 航向辅助求解，该帧标记 `independentHeading=false`（航向不是独立视觉观测，不能再当独立航向加权）。
- 单位：相机外参用 m / rad；Pigeon 安装角用**度**。不要混用。

## 仿真

SIM 相机从独立 `PhysicsWorld` 的曝光历史生成图像投影，按延迟时刻交付解算。**不能从 `FusedPose` 反向生成观测**（那是估计值，不是真值）。

每个相机独立 commissioning，名称和后端由选中的 profile 决定。融合与时间逻辑见 `localization/AGENTS.md`，日志键见 `docs/reference/logging.md`。
