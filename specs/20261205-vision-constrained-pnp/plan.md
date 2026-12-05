# 实施计划

## 技术设计

### 职责与线程边界

不改变现有线程模型。`VisionIOPhotonVision.updateInputs` 是主线程 `Vision.updateInputs` 同步调用（非独立 IO 线程）；`Solver.solve` 在其内同步执行 Constrained，不新增线程或异步设备路径。`Vision.updateInputs` 在 `Logger.processInputs` 后逐相机去重、筛选并发布 `VisionObservation`；`Localization.observe` 在主线程按曝光时刻融合。

### Solver 流程

`solve(result)` 按下表顺序求解，决策表见 spec.md 第 3.1 节。此处补充判定规则。

### tryConstrained 判定规则

`tryConstrained(result, time)` 返回 `FrameObservation` 或 `null`（null 表示不适用，继续后续回退）。步骤：

1. **收集可见已知标签**：从 `result.getTargets()` 取 `fieldTagIds.contains(id)` 的目标。空 → 返回 null。
2. **逐 Tag 角点边界**：每个已知 Tag 必须 `target.getDetectedCorners().size()==4` 且全 `Double.isFinite`。任一不满足 → 返回 null（不用总角点数 `% 4==0` 替代）。
3. **取内参**：`calibration.get()`；`empty` → 返回 null。
4. **取曝光航向**：`heading.apply(time)`；`empty` → 返回 null。
5. **选 seed**：在已知 Tag 中先筛 `getPoseAmbiguity()` finite 且 `>= 0`（有效非负）且由其 `bestCameraToTarget` 反推的 `seedPose` finite 的候选；再按歧义最低、并列 Tag ID 升序选 seed。可靠（≤0.2）优先，高歧义（>0.2）作候选。`poseAmbiguity == -1` 保留 -1 不回填为 0，不进入候选；NaN/Infinity 不进入候选。无有效候选 → 返回 null。此处"候选"仅指 seed 的有限 Pose/有效歧义筛选；角点集合已在步骤 2 统一判定，任一已知 Tag 角点无效即整帧返回 null，不在 seed 阶段逐角点豁免。
6. **注入航向**：`estimator.resetHeadingData(time, exposureHeading)`。
7. **调用**：`estimator.estimateConstrainedSolvepnpPose(result, cameraMatrix, distCoeffs, seedPose, false, 1.0)`。完整 `result` 传入库，库内部按 `fieldTagIds` 过滤；本项目 `frame()` 的 `countValidTags` 对返回的 `targetsUsed` 做已知+不重复校验。
8. **成功** → `frame(CONSTRAINED, pnp.estimatedPose, pnp.targetsUsed, seedTag.getPoseAmbiguity(), false)`。ambiguity 保留 seed Tag 原始值，不写 -1。
9. **失败**（`empty`）：`tryConstrained` 在 empty 时按 seed 歧义直接决定——seed 歧义 ≤0.2（可靠 seed）直接返回 `SINGLE_TAG_PNP`（`independentHeading=true`，沿用已有 seed PnP）；seed 歧义 >0.2（高歧义 seed）返回 null，不产生 `SINGLE_TAG_PNP`，由 `solve` 后续回退航向辅助或 `NO_SOLUTION`。即 empty 的回退判定在 `tryConstrained` 内完成，不在 `solve` 中二次按 seed 处理。

### headingScaleFactor 取值

- 代价函数形式已从实际 casadi 脚本（`/tmp/frc-casadi-costs-36248706.py`）与 wrapper（`/tmp/frc-casadi-wrapper-36248706.cpp`）核实：归一化图像坐标重投影误差平方和 + `headingScaleFactor × (gyroYaw − robotYaw)²`，yaw 直接相减无 `angleModulus`。`headingScaleFactor` 是两类代价的相对权重，**非融合 std**。
- 初始值 **1.0** 是未调参的候选相对权重，**不自动使归一化重投影误差与 yaw 弧度偏差同量级**——二者实际量级关系取决于角点几何与航向偏差，须 SIM 验证。不引用无依据的"单角点误差通常 1e-2"数值。
- `headingFree=false` 时传 1.0；不自动按 10× 上下调到测试通过。SIM 中对曝光时刻 GroundTruth 比较，若需调整记录在 `report.md` 并 review。
- ±π 边界验证见 test-plan FR-014：用同一合法几何在 π−ε 及 −π+ε 两侧曝光航向分别测，wrap 后 yaw 误差与平移连续且 finite；不只检查不崩溃。

### rejection() WeakSingleTag 例外（r3 新增）

`FrameObservation.rejection` 当前对 `tagCount==1 && solve != SINGLE_TAG_PNP && solve != HEADING_ASSISTED_SINGLE_TAG && ambiguity > 0.2` 返回 `WeakSingleTag`。r3 把 `CONSTRAINED` 加入例外列表（与 `SINGLE_TAG_PNP`、`HEADING_ASSISTED_SINGLE_TAG` 同列），使高歧义 seed 成功的 CONSTRAINED 帧不被误拒。有限值、时间、`tagCount`、场地边界、高度筛选仍生效。改动集中在 `FrameObservation.rejection` 的 `solve !=` 判定，不影响其他策略。

### 内参供应设计

新增 record `CameraCalibration(Matrix<N3,N3> cameraMatrix, Matrix<N8,N1> distCoeffs)`。

`Solver` 构造增加 `Supplier<Optional<CameraCalibration>> calibration` 参数。`VisionIOPhotonVision` 构造 Solver 时传入调用 `camera.getCameraMatrix()`/`getDistCoeffs()` 的回调；`isEmpty` 时返回 `Optional.empty()`。SIM 读取端复用同一构造。不新增 `CalibrationPresent` 诊断字段。

`new FrameObservation.Solver(...)` 调用方（已核对源码搜索）：

| 位置 | 用途 | 改动 |
| --- | --- | --- |
| `VisionIOPhotonVision` 构造器 | 生产 Solver | 增 `calibration` 回调实参 |
| `FrameObservationSolverTest` 各 `new Solver` | 单测 | 增测试用内参回调（含 `noCalibration()` 与 `() -> Optional.of(CALIBRATION)` 两种） |

`new Camera(...)` 调用仅 `VisionConfig.create()`（3 处），测试经 `VisionConfig.combatA().cameras().get(0)` 取 `Camera`，不直接构造。

### 删除 commissioned 的具体改动

| 文件 | 改动 |
| --- | --- |
| `VisionConfig.java` | `Camera` record 删 `boolean commissioned`；`create()` 三台 `new Camera(...)` 删 `false` 实参 |
| `VisionIOCombatA.java` | `buildCameras` 删 `if (!camera.commissioned()) continue;`；注释更新 |
| `VisionIOCombatB.java` | 无直接改动（复用 `buildCameras`） |
| `VisionIOPhotonVisionSim.java` | 无改动（当前不检查 `commissioned`） |

不新增 `disabled`/`ready` 等字段。断连由 `inputs.connected` 与逐相机 `Connected` 展示。

### 逐相机 Connected 与 Dashboard

`Vision.updateInputs` 中，在 `Logger.processInputs` 后现有 `decisions` 循环前增加逐相机 `Connected` 输出：对每个 `inputs.cameras[i]` 输出 `Logger.recordOutput(“Vision/” + name + “/Connected”, inputs.connected[i])`。

- 不新增逐相机 `Alert`、`lastAcceptedByCamera` Map、`CalibrationPresent`、`ConstrainedHeadingFree`。
- 保留整体 `Vision/Healthy`（0.5 s 内 Published 观测）语义不变。
- Dashboard：更新 `dashboards/advantagescope/vision.json` 视觉页——删 `ResidualMeters` 三条引用；改为展示逐相机 `Vision/<camera>/Connected`（boolean）、现有 `Vision/<camera>/Decision`（String）、`Vision/Healthy`（boolean）。不扩展其他布局。

### SIM 内参链路确认

- `SimCameraProperties.setCalibration(960, 720, Rotation2d.fromDegrees(100))`；`PhotonCameraSim.submitProcessedFrame` 发布 `cameraIntrinsics`/`cameraDistortion` 到 NT。
- 读取端 `PhotonCamera.getCameraMatrix()/getDistCoeffs()` 从 NT 读取。首次读取可能先有 result 而矩阵尚未可见，IO 边界返回 empty，`tryConstrained` 跳过，后续帧有值。不阻塞、不抛异常。

### REPLAY 边界

- `FrameObservation` 是 `@AutoLog` 结构化输入，REPLAY 由 `Logger.processInputs` 恢复，包含 `solve` 枚举与 `independentHeading`。
- 新增 `CONSTRAINED` 枚举值追加在末尾。实际 WPILib 2027alpha8 `StructGenerator.genEnum` 按 ordinal 写 int32（4 字节），schema 包含全部名称/值；追加 `CONSTRAINED` 保持旧枚举编号，但 schema 描述变化。本次 REPLAY 已完成共同完整周期 18 个所选字段验证（0 差异）、3174 独立帧恢复，残尾明确报告，结果见 report.md；不声称所有旧 schema 日志兼容。不造兼容层。`FrameObservation` 结构体实际 109 字节（int32 cameraIndex + int64 sequence + 11×double + int32 tagCount + bool independentHeading + int32 solve = 4+8+88+4+1+4），证据由官方 RobotPy 2027.0.0a8 DataLogReader 实际读取 sim 日志 `/.schema/struct:FrameObservation` 得到。
- REPLAY 不重新运行 `estimateConstrainedSolvepnpPose`；`independentHeading=false` 的 CONSTRAINED 帧在 `Localization.fuseObservation` 中 yaw std=1e6，与 `HEADING_ASSISTED_SINGLE_TAG` 一致。
- 不重构 REPLAY 重新运行原始 `PhotonPipelineResult`；回放不重跑原 Photon 求解。

### 日志契约变化

| 字段 | 变化 |
| --- | --- |
| `Vision/<camera>/Connected` | 新增 boolean，逐周期 |
| `/Vision/Frames` | `SolveStrategy` 枚举新增 `CONSTRAINED`；本次 REPLAY 已完成共同完整周期 18 个所选字段验证，结果见 report.md |
| 其余日志键 | 不变（不新增 CalibrationPresent/ConstrainedHeadingFree） |

### 风险与缓解

| 风险 | 缓解 |
| --- | --- |
| `headingFree=false` 时 headingBuffer 空抛异常 | `tryConstrained` 步骤 4 拦截 empty |
| 内参第一帧未发布 | `calibration.get()` 返回 empty 时跳过 Constrained |
| `headingScaleFactor` 不当导致 yaw 或平移劣化 | SIM 对曝光时刻 GroundTruth 验证；不自动调参 |
| 新枚举 REPLAY 行为 | 不声称所有旧 schema 兼容；本次已完成共同完整周期 18 个所选字段验证、残尾明确报告 |
| native Optional 成功 ≠ 收敛/精度 | 保留现有 `rejection()` 质量筛选；不夸大精度 |
| 真实倾斜破坏地面假设 | 如实说明，不声称”位置只来自角点” |

### 实施顺序

1. `VisionConfig` 删 `commissioned` 字段与工厂调用；`VisionIOCombatA.buildCameras` 删跳过分支。编译。
2. `FrameObservation` 新增 `CONSTRAINED` 枚举、`CameraCalibration` record、`Solver` 构造增加 `calibration` 参数；实现 `tryConstrained`。`rejection()` 的 `WeakSingleTag` 例外加入 `CONSTRAINED`。
3. `VisionIOPhotonVision` 构造 Solver 传入内参回调。`VisionAssembly` 不增 `samplePose`；更新 `VisionAssembly` 中"未 commissioning 的相机跳过"过时注释为"默认启用全部配置真实相机，断连由 Connected 展示"。
4. `Vision` 增加逐相机 `Connected` 输出；更新 `dashboards/advantagescope/vision.json`。
5. 单元测试覆盖 FR-001 至 FR-014、FR-017；`new Solver` 调用（测试中多处 + 生产 `VisionIOPhotonVision` 构造器 1 处）均增内参回调实参。
6. `./gradlew build` + `./gradlew run -Dfrc.sim.seed=6766` SIM 观测；REPLAY 验证。
7. 视觉 AGENTS/logging/calibration 文档按本需求更新（记在 tasks），不改其他机构开关。核对 diff，完成 `report.md`。

## 改动对应

| 需求 | 涉及文件或行为 | 实施方式 | 验证 |
| --- | --- | --- | --- |
| FR-001/002 | `VisionConfig.java`、`VisionIOCombatA.java` | 删 `commissioned` 字段与跳过分支 | T01 |
| FR-003 | `FrameObservation.Solver.tryConstrained` | 新增 Constrained 分支（`headingFree=false`） | T02-T05 |
| FR-004 | `tryConstrained` seed 选择 | 已知 Tag 中选有效歧义最低者 | T02,T03 |
| FR-005 | `tryConstrained` 失败回退 | empty + 可靠 seed → SINGLE_TAG_PNP；empty + 高歧义 seed → 不接受 | T04,T05 |
| FR-006 | `tryConstrained` 不可用回退 | 缺内参/航向/角点/seed 返回 null | T06-T09 |
| FR-007 | `tryConstrained` 航向注入 | 调用前 `resetHeadingData` | T02,T03 |
| FR-008 | `tryConstrained` ambiguity | 保留 seed Tag 原始 `poseAmbiguity` | T02,T03 |
| FR-009 | `Vision.updateInputs` | 逐相机 `Connected` 输出 | T10 |
| FR-010 | `dashboards/advantagescope/vision.json` | 删 ResidualMeters，加 Connected/Decision/Healthy | T11 |
| FR-011 | 全局 | 未新增 Alert/CalibrationPresent/ConstrainedHeadingFree/samplePose；Vision 原有 `staleAlert` 存在且未改 | T12 |
| FR-012 | `VisionIOPhotonVisionSim` | 复用同一入口；SIM 内参链路 | T13 |
| FR-013 | `FrameObservation` 枚举、`Localization.fuseObservation` | 追加 `CONSTRAINED`；本次 REPLAY 已完成共同完整周期 18 个所选字段验证，结果见 report.md | T14 |
| FR-014 | `tryConstrained` ±π 边界 | 同一合法几何 π−ε/−π+ε 两侧曝光航向连续性 | T15 |
| FR-015 | 全局 | `./gradlew build` | T16 |
| FR-016 | SIM 对曝光时刻 GroundTruth | `./gradlew run -Dfrc.sim.seed=6766`；拟议门槛，须出现 Constrained 样本 | T17 |
| FR-017 | `FrameObservation.rejection` | `WeakSingleTag` 例外含 CONSTRAINED | T18 |
