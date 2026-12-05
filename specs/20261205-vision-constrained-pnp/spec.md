# Vision Constrained SolvePnP Full Spec

日期：2026-12-05；Revision：r3；状态：approved。
用户确认：r3 已批准（2026-12-05）。
原文："可以，和 glm5.2 分工执行"。分工：FRC Java 与完整 Full spec 由 GLM 5.2 写；协调者负责研究复核、SIM/REPLAY、数据观测与验收并持续反馈。
关联 spec：无直接前序；r2 经协调者研究复核修订为 r3，修订原因见第 6 节，r1/r2 历史未批准。
分支：`feature/vision-constrained-pnp`；基线：`e57e5742d01d1a5fbd05a9484b529c42b03d1ed7`。

## 1. 背景与目标

### 需求来源

用户要求两项视觉改动并优先验证 Constrained SolvePnP 的航向辅助路线：

1. **删除相机 `commissioned` 配置**。`VisionConfig.Camera` 自定义 `commissioned` 布尔，CombatA/B 据此跳过相机，默认实车不接入真实相机。用户要求默认启用全部配置真实相机；断连在 dashboard 展示。
2. **优先验证 Constrained SolvePnP**。当前无 MultiTag 时走”可靠单 Tag PnP → 历史航向辅助 → 无解”。PhotonVision 依赖（`dev-v2027.0.0-alpha-2-90-g36248706`）已提供 `estimateConstrainedSolvepnpPose`，用角点在地面平面优化 x/y/yaw 并加入航向约束。本项目尚未调用。用户重点是单 Tag 时的航向辅助。

### 目标行为

- 在共用 `Solver` 新增 Constrained 分支，位于 MultiTag 之后、可靠单 Tag PnP 之前；**仅 `headingFree=false`、`independentHeading=false` 单路线**，曝光历史航向注入后调用，种子来自同帧已知单 Tag PnP（可靠优先、高歧义作候选）。
- MultiTag 成功直接返回，`independentHeading=true`，不被 Constrained 覆盖；保留首帧多 Tag 自动初始化与长期独立航向修正。
- Constrained 失败或不可用时回到原有合格单 Tag PnP → 航向辅助 → NO_SOLUTION 顺序；高歧义 seed 失败不当合格观测接受。
- 删除 `VisionConfig.Camera.commissioned`；所有配置真实相机默认接入。
- 逐相机输出 `Connected`；dashboard 视觉页展示真实字段。
- 不新增 samplePose 回调、CalibrationPresent、ConstrainedHeadingFree、逐相机 Alert 或替代启用开关。

### 非目标

- 不改 MultiTag 协处理器联合解的成功路径（保持直接返回、`independentHeading=true`）。
- 不改 `Localization` 融合公式、历史范围（1.5 s）、reset 语义或预测逻辑。
- 不改 `VisionObservation` 记录形状；不新增视觉观测来源或把里程计当视觉测量注入。
- 不升 PhotonVision 依赖版本、不打补丁。
- 不重构 REPLAY 重新运行原始 `PhotonPipelineResult` 求解。
- 不做实车部署、固件刷写或平台标定。
- 不新增 `headingFree=true` 路线（用户优先验证航向辅助，非自由航向）。

## 2. 现状与调研

### 现有数据流

`VisionIOPhotonVision.getAllUnreadResults` 排空未读帧 → `FrameObservation.Solver.solve` 按质量优先选择 → `Vision.updateInputs`（主线程，`Logger.processInputs` 后）逐相机去重与筛选 → `Localization.observe` 按曝光时刻融合。真实与仿真共用同一 `Solver` 与读取入口。**`VisionIOPhotonVision.updateInputs` 是主线程 `Vision.updateInputs` 同步调用，不是独立 IO 线程**；Constrained 在 `Solver.solve` 内同步调用，不新增线程。

### 当前 Solver 回退顺序

1. `estimateCoprocMultiTagPose` 成功 → `MULTITAG`，`independentHeading=true`，不读 headingBuffer。
2. `pickReliableSingleTag`（已知 ID + 有效歧义 ≥0 且 ≤0.2 的最低歧义目标）→ 完整 PnP 反推，`SINGLE_TAG_PNP`，`independentHeading=true`。
3. 曝光时刻历史航向可用 → `resetHeadingData` + `estimatePnpDistanceTrigSolvePose` → `HEADING_ASSISTED_SINGLE_TAG`，`independentHeading=false`。
4. `NO_SOLUTION`（`tagCount=0`，由 `rejection` 以 NoSolution 拒绝）。

解算后被质量筛选拒绝不重试其他策略。航向来自 `VisionAssembly` 的 `drive.localization()::sampleHeading`（1.5 s、禁止越界钳制）。用户未要求删除 Trig 路线，本 spec 保留并明确其执行时机。

### Constrained 官方 API（commit 36248706，已核源码）

`PhotonPoseEstimator.estimateConstrainedSolvepnpPose(result, Matrix<N3,N3> cameraMatrix, Matrix<N8,N1> distCoeffs, Pose3d seedPose, boolean headingFree, double headingScaleFactor)`：

- `headingFree=false` 时用 `headingBuffer` 曝光时刻样本覆盖 `seedPose` rotation，代价加入航向偏差惩罚。
- **即使 `headingFree=true`，源码第 391 行无条件 `headingBuffer.getSample(...).get()`**——曝光时刻必须有航向样本。本 spec 仅用 `headingFree=false`，调用前 `heading.apply(time)` 必须成功。
- 返回 `EstimatedRobotPose`（z≈0、roll≈0、pitch≈0）。**Optional 成功不保证收敛或精度**：native 到 100 迭代上限直接 return x，平移不保证完全不受初值影响；真实倾斜破坏地面假设，如实说明。
- 代价函数：**归一化图像坐标**重投影误差平方和 + `headingScaleFactor × (gyroYaw − robotYaw)²`。`OpenCVHelp.undistortPoints` 输出去畸变后像素，native wrapper 再转 `(u-cx)/fx`、`(v-cy)/fy` 归一化坐标——非原始像素，非融合 std。yaw **直接相减无 angleModulus**，需测 ±π 边界。
- native 支持 1～10 Tag，超过返回失败；检查 `corners.size() % 4 == 0`（本项目另做逐 Tag 4 有限角点边界）。
- `PhotonCamera.getCameraMatrix()` 返回 `Optional<Matrix<N3,N3>>`，`getDistCoeffs()` 返回 `Optional<Matrix<N8,N1>>`，从 NT 读取；库自身补零高阶系数，无需项目自建。SIM 中 `PhotonCameraSim.submitProcessedFrame` 发布内参与畸变到 NT，读取端同入口。首次读取可能先有 result 而矩阵尚未可见，IO 边界明确缺数据时跳过 Constrained。

相关强队、框架一手依据与采纳结论见 [调研](research.md)。

## 3. 拟议方案

### 3.1 Solver 新增 Constrained 分支

`FrameObservation.Solver.solve` 按下表顺序求解。MultiTag 路径完全不变；新增 Constrained 分支位于 MultiTag 之后、可靠单 Tag PnP 之前。详细判定规则见 [实施计划](plan.md)。

| 场景 | 输入条件 | 执行 | 输出 (strategy, independent, ambiguity) | 失败分支 |
| --- | --- | --- | --- | --- |
| MultiTag 成功 | `estimateCoprocMultiTagPose` present | MultiTag（不变） | `MULTITAG, true, -1` | — |
| Constrained 成功 | 无 MultiTag + ≥1 已知 Tag 各 4 有限角点 + 内参可用 + 曝光航向可用 + 同帧单 Tag PnP seed | `estimateConstrainedSolvepnpPose(headingFree=false, headingScaleFactor=1.0)` | `CONSTRAINED, false, seed Tag 原始 ambiguity` | → 可靠单 Tag PnP / 航向辅助 / NO_SOLUTION |
| Constrained 不可用 | 缺内参 / 缺曝光航向 / 无已知 Tag / 已知 Tag 角点非 4 或非有限 / 无 seed | 跳过 Constrained | 不产生 CONSTRAINED 帧 | → 可靠单 Tag PnP / 航向辅助 / NO_SOLUTION |
| Constrained empty + 可靠 seed | Constrained 返回 empty，seed Tag 歧义 ≤0.2 | 返回 seed 单 Tag PnP | `SINGLE_TAG_PNP, true, 原始 ambiguity` | → 航向辅助 / NO_SOLUTION |
| Constrained empty + 高歧义 seed | Constrained 返回 empty，seed Tag 歧义 >0.2 | **不**接受高歧义 seed 为合格观测 | 不产生 SINGLE_TAG_PNP | → 航向辅助 / NO_SOLUTION |
| 可靠单 Tag PnP（Constrained 跳过时） | 合格单 Tag（歧义 ≤0.2） | 现有 PnP 反推（不变） | `SINGLE_TAG_PNP, true, 原始 ambiguity` | → 航向辅助 / NO_SOLUTION |
| 航向辅助（Trig） | 完整单 Tag 不可靠 + 曝光航向可用 | `estimatePnpDistanceTrigSolvePose`（不变） | `HEADING_ASSISTED_SINGLE_TAG, false, 原始 ambiguity` | → NO_SOLUTION |
| 无解 | 以上均不成立 | 不求解 | `NO_SOLUTION, false, -1` | 终态 |

种子选择：在已知 Tag 中先筛 `getPoseAmbiguity()` finite 且 `>= 0`（有效非负）且 seedPose finite 的候选；再按歧义最低、并列 Tag ID 升序选 seed。可靠（≤0.2）优先，高歧义（>0.2）作候选；`poseAmbiguity == -1` 保留 -1 不回填为 0，不进入 seed 候选；NaN/Infinity 不进入候选。完整 `result` 任一已知 Tag 角点非 4 或非 finite，则整帧不调用 Constrained，回到可靠 PnP/Trig；"其他候选继续"仅指 seed 有限 Pose/有效歧义的筛选，不适用于角点边界。高歧义 seed 仅可作优化初值，不放宽 Constrained 失败后的可靠单 Tag PnP 资格（见上表"Constrained empty + 高歧义 seed"行）。yaw 由曝光航向替换（`headingFree=false`），seed 平移仅作优化初值，**不构成独立视觉航向**；最终 x/y 来自角点重投影误差与地面约束的最小化，但不声称"最终位置一定只来自角点"。Constrained 成功后仍经现有 `rejection()` 质量筛选（z 范围、场地边界等）；上层拒绝不重试。

`rejection()` 的 `WeakSingleTag` 例外：当前 `tagCount == 1` 且 `solve` 非 `SINGLE_TAG_PNP`、非 `HEADING_ASSISTED_SINGLE_TAG` 时按 `ambiguity > 0.2` 拒绝。r3 新增 `CONSTRAINED` 加入此例外——Constrained 成功帧 `independentHeading=false`，即使 seed Tag 原始歧义 >0.2 也不被 `WeakSingleTag` 拒绝，仍保留有限值、时间、`tagCount`、场地边界与高度筛选。r2 缺此例外会使高歧义 seed 的 Constrained 成功帧被 `.9 > .2` 误拒，等同于 Constrained 对高歧义 seed 永不生效。

未知/重复 ID 处理：完整 `result` 传入库，库内部按 `fieldTagIds` 过滤已知 Tag；本项目 `frame()` 的 `countValidTags` 对返回的 `targetsUsed` 做已知+不重复校验，不合法以 `tagCount=0` 交付。角点边界：每个已知 Tag 必须恰有 4 个有限角点（`target.getDetectedCorners().size()==4` 且全 finite），否则跳过 Constrained——不只用总角点数 `% 4==0`。

### 3.2 内参供应

`Solver` 构造增加 `Supplier<Optional<CameraCalibration>> calibration`，其中 `CameraCalibration(Matrix<N3,N3> cameraMatrix, Matrix<N8,N1> distCoeffs)` 为新增 record。`VisionIOPhotonVision` 传入调用 `camera.getCameraMatrix()/getDistCoeffs()` 的回调；SIM 读取端复用同一构造。每次 `solve` 时读取最新内参；第一帧前 NT 未发布时返回 `Optional.empty()`，跳过 Constrained 并回退，不抛异常。不新增 `CalibrationPresent` 诊断字段。

构造器调用方清单（已核对当前源码搜索）：

- `Camera` record 删 `commissioned` 字段：`new Camera(...)` 实际调用仅 `VisionConfig.create()`（3 处，第二实参 `false`）。测试文件 `FrameObservationSolverTest`、`VisionTest` 均经 `VisionConfig.combatA().cameras().get(0)` 取 `Camera`，不直接 `new Camera(...)`，无需改构造实参。
- `Solver` 构造增加 `calibration` 参数（**不增 `samplePose`**）：生产调用在 `VisionIOPhotonVision` 构造器（传入调用 `camera.getCameraMatrix()/getDistCoeffs()` 的回调）；测试调用在 `FrameObservationSolverTest`（各 `new Solver` 均增内参回调实参，含 `noCalibration()` 与 `() -> Optional.of(CALIBRATION)` 两种）。所有调用均已传入 `calibration`。`VisionIOPhotonVisionSim` 经 `VisionIOPhotonVision` 间接复用同一构造，无单独 Solver 构造点。r3 审批前的基线计数（生产 1 处 + 测试 7 处 = 合计 8 处）属历史核对记录，当前以本段调用位置描述为准。
- `VisionIOPhotonVisionSim.createCameraSims` 读 `config.cameras()`，不检查 `commissioned`，无改动。

### 3.3 删除 commissioned

- `VisionConfig.Camera` 删除 `boolean commissioned`；`combatA()`/`combatB()` 工厂删除 `false` 实参。
- `VisionIOCombatA.buildCameras` 删除 `if (!camera.commissioned()) continue;`；所有配置相机建 `VisionIOPhotonVision`。
- `VisionIOCombatB` 复用 `buildCameras`，无直接改动。
- `VisionIOPhotonVisionSim.createCameraSims` 当前不检查 `commissioned`，无改动。
- 不新增替代启用开关；断连由 `Connected` 展示。

### 3.4 逐相机 Connected 与 Dashboard

- `Vision.updateInputs` 在 `Logger.processInputs` 后逐相机输出 `Logger.recordOutput("Vision/" + name + "/Connected", inputs.connected[i])`。
- 保留 `Vision/Healthy`（0.5 s 内 Published 观测）语义不变；**Published ≠ Localization Accepted**。
- 不新增逐相机 Alert、`lastAcceptedByCamera` Map、`CalibrationPresent`、`ConstrainedHeadingFree` 或 ready/calibration gate。缺 Tag 与断连用 `Connected`、现有 `Decision`、`TagPoses` 区分；无新帧时 `Decision` 可能保留旧值，不作即时健康判据。
- Dashboard：更新 `dashboards/advantagescope/vision.json` 视觉页——删已不存在的 `ResidualMeters` 引用，展示逐相机 `Connected`（boolean）、现有 `Decision`（String）与 `Vision/Healthy`（boolean）。不扩展其他布局。

### 3.5 SolveStrategy 枚举

新增 `CONSTRAINED`，追加在枚举末尾（`NO_SOLUTION` 之后）。实际 WPILib 2027alpha8 `StructGenerator.genEnum` 按 ordinal 写 int32（4 字节），schema 包含全部名称/值；追加 `CONSTRAINED` 保持旧枚举编号，但 schema 描述变化。本次 REPLAY 已完成共同完整周期验证（见 3.7 与 report.md），不声称所有旧 schema 日志兼容。不声称 ordinal 兼容，不造兼容层或旧数据回填。`FrameObservation` 结构体实际 109 字节（int32 cameraIndex + int64 sequence + 11×double + int32 tagCount + bool independentHeading + int32 solve = 4+8+88+4+1+4），证据由官方 RobotPy 2027.0.0a8 DataLogReader 实际读取 sim 日志 `/.schema/struct:FrameObservation` 得到。

### 3.6 日志契约

新增字段仅 `Vision/<camera>/Connected`（boolean，逐周期）。`/Vision/Frames` 结构化 `FrameObservation` 因新增 `CONSTRAINED` 枚举值而形状变化；本次 REPLAY 已完成共同完整周期验证（见 3.7 与 report.md）。其余日志键不变。

### 3.7 SIM / REPLAY 边界

- SIM：生产端 `PhotonCameraSim.submitProcessedFrame` 已发布内参；读取端用 `PhotonCamera.getCameraMatrix/getDistCoeffs` 获取。不新增 sim-only 求解路径。SIM 验证 Constrained 结果对独立 `PhysicsWorld` 真值时，**按曝光时刻 GroundTruth 比较**，不按 publish 时刻真值比较 capture 位姿。
- 日志路径事实（`Robot.java` 第 89-104 行 `configureLogging`）：SIM 用 `WPILOGWriter` 默认写 worktree 当前目录 `logs`（即 `<worktree>/logs`）。`Robot.java` 虽有 `frc.log` 读取，但 `build.gradle` 的 JavaExec 仅透传 `frc.sim.pose`/`frc.sim.alliance`/`frc.sim.seed`，未透传 `frc.log`，故标准 `./gradlew run` 不能用 `-Dfrc.log=<目录>` 覆盖；本次按实际默认路径 `<worktree>/logs` 记录，不改 `build.gradle`。REPLAY 由 `LogFileUtil.findReplayLog()` 取源日志路径（`AKIT_LOG_PATH` 指向源 `.wpilog`），输出 `LogFileUtil.addPathSuffix(path, "_replayed")` 写源文件同目录加 `_replayed`。SIM 源日志取本次 `./gradlew run` 实际运行输出，按元信息/场景筛选，不虚构尚不存在的文件。
- REPLAY：恢复结构化 `FrameObservation`（含 `CONSTRAINED` 策略与 `independentHeading` 标记）后重算筛选/融合，不重新运行 Constrained。`independentHeading=false` 的 CONSTRAINED 帧在 `Localization.fuseObservation` 中 yaw std=1e6 仅融合平移。本次 REPLAY 已完成：3174 独立帧恢复，共同完整周期 18 个所选比较字段 0 差异；源日志有 1 个不完整末周期未处理，结果 JSON 明确报告残尾。比较字段为所选 18 项，非所有字段；不声称所有旧 schema 日志兼容。结果见 report.md。

### 3.8 不发生变化的

- `Localization` 融合公式、历史范围、reset 语义、`suitableForInitialization`（多 Tag 初始化）规则。
- MultiTag 协处理器路径与独立航向。
- `drive`/`lights`/`elevator` 的 commissioning 与开关。
- PhotonVision 依赖版本。

## 4. 需求与验收

| ID | 需求 | 可判定的验收标准 | 验证方式 |
| --- | --- | --- | --- |
| FR-001 | 删除 `VisionConfig.Camera.commissioned` 字段及 `buildCameras` 跳过分支 | `VisionConfig.Camera` 无 `commissioned` 访问器；`VisionIOCombatA.buildCameras` 无 `commissioned` 分支；`combatA()/combatB()` 产 3 台相机；编译通过 | 编译 + 单元测试 |
| FR-002 | 默认启用所有配置真实相机 | CombatA/B 真实 IO 组合包含全部 3 台 `VisionIOPhotonVision`，无人工跳过 | 单元测试 + 编译 |
| FR-003 | 无 MultiTag 时尝试 Constrained（`headingFree=false`） | 无 MultiTag、有已知 Tag 各 4 有限角点、内参可用、曝光航向可用、有 seed 时调用 `estimateConstrainedSolvepnpPose` 传 `headingFree=false`；成功返回 `CONSTRAINED`，`independentHeading=false`；高歧义 seed 成功帧经 `rejection()` 不被 `WeakSingleTag` 误拒（见 FR-017） | 单元测试 |
| FR-004 | Constrained 种子来自同帧已知单 Tag PnP（可靠优先、高歧义候选） | 在已知 Tag 中先筛 finite 且 ≥0 歧义且 seedPose finite 候选，再按歧义最低、并列 Tag ID 升序选 seed；可靠（≤0.2）优先；`ambiguity==-1` 不回填、不进候选；NaN/Infinity 不进候选；无已知 Tag 或无有效候选时跳过 Constrained；完整 `result` 任一已知 Tag 角点非 4 或非 finite 则整帧不调用 Constrained，其他候选继续仅指 seed 有限 Pose/有效歧义筛选 | 单元测试 |
| FR-005 | Constrained empty + 可靠 seed 返回 `SINGLE_TAG_PNP`；高歧义 seed empty 不当合格观测 | Constrained 返回 empty 且 seed 歧义 ≤0.2 → `SINGLE_TAG_PNP, true`；seed 歧义 >0.2 → 不产生 `SINGLE_TAG_PNP`，回退航向辅助或 `NO_SOLUTION` | 单元测试 |
| FR-006 | Constrained 不可用回退原有顺序 | 缺内参/缺曝光航向/无已知 Tag/角点非 4 或非有限/无 seed → 跳过 Constrained → 可靠单 Tag PnP → 航向辅助 → `NO_SOLUTION` | 单元测试 |
| FR-007 | 调用 Constrained 前注入曝光航向 | `heading.apply(time)` 成功后 `estimator.resetHeadingData(time, heading)`；`headingFree=false`；不抛 `NoSuchElementException` | 单元测试 |
| FR-008 | 保留原始 ambiguity | Constrained 帧的 `ambiguity` = seed Tag 原始 `poseAmbiguity`，不统一写 -1 | 单元测试 |
| FR-009 | 逐相机 `Connected` 输出 | `Vision/<camera>/Connected` 逐周期输出 `inputs.connected[i]`；`Vision/Healthy` 语义不变 | 单元测试 + SIM 观测 |
| FR-010 | Dashboard 视觉页展示真实字段 | `dashboards/advantagescope/vision.json` 无 `ResidualMeters` 引用；展示逐相机 `Connected`、`Decision`、`Vision/Healthy`；不扩展其他布局 | 代码审读 + SIM 观测 |
| FR-011 | 不新增替代启用开关、Alert、CalibrationPresent、ConstrainedHeadingFree、samplePose 回调 | 全局搜索确认无新增字段或 gate；`Solver` 构造仅增加 `calibration` 参数 | 代码审读 |
| FR-012 | SIM 读取端复用同一 Constrained 入口与内参链路 | SIM 中 `VisionIOPhotonVision` 经 `getCameraMatrix/getDistCoeffs` 取得 SimCameraProperties 内参；`Solver` 调用同一 Constrained 路径 | SIM 运行 + 日志观测 |
| FR-013 | REPLAY 恢复 `CONSTRAINED` 帧 | REPLAY 日志含 `CONSTRAINED` 帧时 `independentHeading` 标记保留；yaw std=1e6 仅融合平移；不重新运行 Constrained；新枚举 REPLAY 行为实测 | REPLAY 运行 |
| FR-014 | ±π yaw 连续性验证 | 用同一合法几何，分别在曝光航向 π−ε 与 −π+ε 两侧构造场景调用 Constrained；wrap 后 yaw 误差与平移均连续且 finite。`headingFree=false` 覆盖 seed yaw，故跨边界 seed 本身不能单独证明 native 连续性——必须两侧曝光航向分别测。若 native 返回 empty，该场景不能记精度通过。缺曝光航向 empty 与 native 失败回退另属 FR-006 测试，不在本项 | 单元测试 |
| FR-015 | 标准 build | `./gradlew build` 通过（Spotless + 编译 + 全部测试 + JNI 桌面加载） | 标准构建 |
| FR-016 | SIM Constrained 对曝光时刻 GroundTruth | `./gradlew run` SIM 默认随机种子 6766（`-Dfrc.sim.seed=6766`，与 `VisionIOPhotonVisionSim` 默认一致），起点候选 (2.5, 2, 0)，启动命令 `HALSIM_EXTENSIONS="$PWD/build/jni/release/libhalsim_ds_socket.dylib" ./gradlew run -Dfrc.sim.seed=6766 -Dfrc.sim.pose=2.5,2,0`。按曝光时刻 `Simulation/GroundTruth` 对齐，排除启动前内参尚未可见段。**r3 已批准的验收门槛**：≥20 个独立 CONSTRAINED 帧、p95 平移误差 ≤0.15 m；yaw 不作独立验收（`independentHeading=false`）。0.15 m 目前无"现有航向辅助同场景基线"实测对比。**不得关闭 MultiTag 或注入 fake FrameObservation 凑通过**；若 SIM 运行无 CONSTRAINED 样本，本项记为**未覆盖**而非通过。**静止已实测**：p95=.001745m、max=.002722m，1051 帧 Constrained 全 independentHeading=false，门槛达成。**运动未覆盖**：MAC_LOCKED_USE_NOT_READY:timed_out，官方 DS 运动输入未操作；不推广实车误差或运动表现 | SIM 运行 + 日志观测 |
| FR-017 | `rejection()` 的 `WeakSingleTag` 例外含 CONSTRAINED | `FrameObservation.rejection` 对 `tagCount==1 && solve==CONSTRAINED` 不按 `ambiguity > 0.2` 拒绝；高歧义 seed 成功的 CONSTRAINED 帧通过 Vision 筛选、产生 `hasHeading=false` 观测交付定位；有限值、时间、`tagCount`、场地边界、高度筛选仍生效 | 单元测试（经 `rejection()` 或 Vision 过滤路径断言，不只测 Solver 返回枚举） |

按任务选择必要边界：禁用、取消、超时、断连、模式切换和回放边界见 test-plan.md。不虚构兼容层；真实硬件操作须单独符合用户授权。

## 5. 实施与未决问题

按 [任务清单](tasks.md) 和 [测试计划](test-plan.md) 实施。

### 未决问题

1. **`headingScaleFactor` 初始值 1.0**：代价函数形式已从实际 casadi 脚本（`/tmp/frc-casadi-costs-36248706.py`）与 wrapper（`/tmp/frc-casadi-wrapper-36248706.cpp`）核实——归一化图像坐标重投影误差平方和 + `headingScaleFactor × (gyroYaw − robotYaw)²`，yaw 直接相减无 `angleModulus`。`headingScaleFactor` 是两类代价的相对权重，**非融合 std**。1.0 是未调参的候选相对权重，**不自动使归一化重投影误差与 yaw 弧度偏差同量级**——二者实际量级关系取决于角点几何与航向偏差，须 SIM 验证。不自动按 10× 上下调到测试通过。SIM 中对曝光时刻 GroundTruth 比较，若需调整记录在 `report.md` 并 review。
2. **高歧义单 Tag seed 的 SIM 表现**：当前允许高歧义作 seed（yaw 由曝光航向替换）；若 SIM 显示高歧义 seed 导致平移劣化，再限制 seed 阈值——需 review。
3. **Constrained 在 SystemCore 的耗时**：官方称 roboRIO ≤2 ms，SystemCore 未实测。SIM 中记录每帧耗时作诊断，非硬门槛。
4. **新枚举 REPLAY 兼容**：实际 WPILib 2027alpha8 `StructGenerator.genEnum` 按 ordinal 写 int32（4 字节），schema 包含全部名称/值；追加 `CONSTRAINED` 保持旧枚举编号，但 schema 描述变化。本次 REPLAY 已完成共同完整周期 18 个所选字段验证、残尾明确报告，结果见 report.md；不声称所有旧 schema 日志兼容，不造兼容层。
5. **内参缺失的真实相机降级**：真实相机未标定时 `getCameraMatrix` 返回 empty，Constrained 跳过，回退现有流程。预期降级，不发 alert。

### 假设

- PhotonVision 依赖 `dev-v2027.0.0-alpha-2-90-g36248706` 的 `estimateConstrainedSolvepnpPose` 行为与已读源码一致。
- `PhotonCameraSim.submitProcessedFrame` 发布的内参能被同进程 `PhotonCamera.getCameraMatrix` 读到（NT 往返）。
- 真实相机倾斜不大时地面假设成立；大倾斜破坏假设，如实说明，不夸大精度。

### 验证缺口

- **JNI 桌面执行已由独立 probe 验证（macOS 单 Tag 理想几何）**：代价函数形式已从 casadi 脚本/wrapper 核实（见未决问题 1），与 JNI 执行验证分开。在本 worktree 执行 `python3 .trae/native-probe/run_probe.py`（javac/java 返回 0，PhotonVision `dev-v2027.0.0-alpha-2-90-g36248706`，Temurin 25.0.2 macOS aarch64，native 取自标准 build `build/jni/release`，官方 RuntimeLoader 加载已提取 native，无 vendor patch/版本变化）。正面与斜视单 Tag：无 heading 返回 empty；有效 heading + 轻微偏移种子返回有限 Pose，平移误差约 0.00004 m / 0.00002 m。证据：`.trae/native-probe/REPORT.md`、`ConstrainedProbe.java`、`java.out`、`java.err`、`run.log`；协调者复跑 `/tmp/frc-vision-native-probe-final.log`。基线 build 62 tests/0 failure（此前已执行，非新行为验收）。这是官方 OpenCVHelp 生成的理想投影、零畸变、精确 heading、单 Tag 两视角，**只证明 JNI 可执行，不当作实车精度、融合精度或完整 SIM 验收**。
- **未由本 probe 验证的边界**：MultiTag、新 Solver 分支、真实内参 NT 往返、±π 连续性、噪声/延迟、REPLAY、完整 SIM、实车、Windows/Linux 均未由本 probe 验证。实车定位精度、实车内参标定、SystemCore 耗时、跨平台加载仍在本 spec 范围外。
- **native Optional 成功 ≠ 收敛/精度保证**：100 迭代上限直接 return x，未实测收敛性与平移对 seed 的依赖程度（理想几何 probe 的极小误差不代表实车或带噪 SIM 精度）。
- **实车定位精度、实车内参标定、SystemCore 耗时、Windows/Linux 平台**：本 spec 范围内不执行。

## 6. 修订与交付

| Revision | 改变了什么 | 文档同步 | 用户确认 |
| --- | --- | --- | --- |
| r1 | 初版：新增 Constrained 分支（双路线 headingFree=true/false）、删除 commissioned、逐相机 health 含 Alert/CalibrationPresent/ConstrainedHeadingFree、SIM/REPLAY 边界 | spec、plan、research、tasks、test-plan | 未批准 |
| r2 | 协调者研究复核修订：MultiTag 保留独立 yaw；Constrained 仅 `headingFree=false` 单路线，种子来自同帧单 Tag PnP（不增 samplePose）；高歧义 seed 失败不当合格观测；保留原有 PnP/Trig 顺序与原始 ambiguity；逐相机 Connected + 真实 Dashboard；删 Alert/CalibrationPresent/ConstrainedHeadingFree；归一化代价说明 + ±π 验证；不声称历史兼容或精度已验证；native probe 未验证 | 同步全部五件套 | 未批准 |
| r3 | r2 最后复核修正：`rejection()` 的 `WeakSingleTag` 例外含 CONSTRAINED（FR-017）；seed 确定性（有效非负歧义 + 有限 Pose 筛选、歧义最低/Tag ID 升序、-1 不回填、单候选不合格不阻止其他）；±π 验证改为两侧曝光航向连续性而非仅不崩溃；测试补齐（MultiTag 无历史/长期独立、双已知 Tag 参与、未知重复 ID 终态、缺 matrix/dist 分别、缺 seed、断连重连、yaw 仅融合平移）；日志路径事实修正（SIM `logs` + `-Dfrc.log`、REPLAY `_replayed`、删 `~/ulog`）；FR-016 删假基线、改拟议门槛 + 默认种子/起点/必须出现 Constrained 样本；native 代价形式已核实、删"未独立 probe"、1.0 不自动同量级；macOS 单 Tag 理想几何 JNI 已通过、完整 SIM/REPLAY/实车未验证，保留精度限制；构造调用清单核对（`new Camera` 仅 VisionConfig、`new Solver` 测试 7 处+生产 1 处=8 处）；三队措辞修正、删"替换254分支"、保留 Trig 事实；错字"内叔"→"内参" | 同步全部五件套 | 已批准（2026-12-05，原文"可以，和 glm5.2 分工执行"） |

目标、范围、行为、验收或关键方案变化时，先更新并 review 修订版。
完成后把最终行为和实际验收写入 [报告](report.md)，不改写已完成历史 spec。
