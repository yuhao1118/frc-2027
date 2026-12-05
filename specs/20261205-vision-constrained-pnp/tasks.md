# 实施任务

按 plan.md 实施顺序执行。每步完成后编译或运行对应测试。

## 阶段 1：删除 commissioned（FR-001、FR-002、FR-011）

- [x] FR-001：`VisionConfig.Camera` record 删 `boolean commissioned`；`create()` 三台 `new Camera(...)` 删 `false` 实参。
- [x] FR-001：`VisionIOCombatA.buildCameras` 删 `if (!camera.commissioned()) continue;` 与注释更新。
- [x] FR-001：`VisionIOCombatB` 确认无直接改动（复用 `buildCameras`）。
- [x] FR-002：编译确认 `combatA()/combatB()` 产 3 台相机，无人工跳过。
- [x] FR-011：全局搜索确认无 `disabled`/`commissioned`/`ready` 替代开关。

## 阶段 2：Constrained 求解分支（FR-003 至 FR-008、FR-014、FR-017）

- [x] FR-003：`FrameObservation.SolveStrategy` 末尾追加 `CONSTRAINED`。
- [x] FR-003：新增 `CameraCalibration(Matrix<N3,N3> cameraMatrix, Matrix<N8,N1> distCoeffs)` record。
- [x] FR-003：`Solver` 构造增加 `Supplier<Optional<CameraCalibration>> calibration` 参数（**不增 `samplePose`**）。
- [x] FR-003/007：实现 `tryConstrained(result, time)`：收集已知 Tag → 逐 Tag 4 有限角点边界 → 取内参 → 取曝光航向 → 选 seed（有效有限非负歧义 + 有限 Pose 筛选、歧义最低/Tag ID 升序）→ `resetHeadingData` → `estimateConstrainedSolvepnpPose(headingFree=false, 1.0)` → 组装 `CONSTRAINED` 帧或返回 null。
- [x] FR-004：seed 选择先筛有效有限非负歧义（`Double.isFinite && >=0`）且 seedPose finite，再按歧义最低、并列 Tag ID 升序；可靠 ≤0.2 优先，高歧义 >0.2 候选；`ambiguity==-1` 不回填、不进候选；NaN/Infinity 不进候选。候选筛选仅指 seed 的有限 Pose/有效歧义；角点集合已在收集阶段逐 Tag 统一判定，任一已知 Tag 角点无效即整帧返回 null。
- [x] FR-005：Constrained empty + 可靠 seed → `SINGLE_TAG_PNP`；empty + 高歧义 seed → 不接受，回退。
- [x] FR-006：缺内参（matrix 与 dist 分别测）/缺航向/无已知 Tag/角点非 4 或非有限/无 seed → 返回 null。
- [x] FR-008：Constrained 帧 `ambiguity` = seed Tag 原始 `poseAmbiguity`，不写 -1。
- [x] FR-014：±π 边界单元测试——同一合法几何在 π−ε 与 −π+ε 两侧曝光航向分别调用，wrap 后 yaw 误差与平移连续且 finite；不只检查不崩溃；native empty 则该场景不记精度通过。
- [x] FR-017：`FrameObservation.rejection` 的 `WeakSingleTag` 例外加入 `CONSTRAINED`；高歧义 seed 成功 CONSTRAINED 帧通过 `rejection()` 不被误拒，测试经 `rejection()` 或 Vision 过滤路径断言 `hasHeading=false`，不只测 Solver 返回枚举。

## 阶段 3：装配与内参供应（FR-012）

- [x] FR-012：`VisionIOPhotonVision` 构造 Solver 传入内参回调（`camera.getCameraMatrix`/`getDistCoeffs`）。
- [x] `VisionAssembly` **不增 `samplePose`**（仅现有 `heading`）；更新"未 commissioning 的相机在 CombatA/B 内部跳过"过时注释为"默认启用全部配置真实相机，断连由 `Connected` 展示"。
- [x] FR-012：`VisionIOPhotonVisionSim` 确认读取端复用同一 `VisionIOPhotonVision` 构造。
- [x] `FrameObservationSolverTest` 各 `new Solver` 均增内参回调实参（提供测试用 cameraMatrix/distCoeffs）；生产 `VisionIOPhotonVision` 构造器 1 处同增。

## 阶段 4：逐相机 Connected 与 Dashboard（FR-009、FR-010、FR-011）

- [x] FR-009：`Vision.updateInputs` 在 `Logger.processInputs` 后逐相机输出 `Vision/<camera>/Connected`。
- [x] FR-009：保留 `Vision/Healthy` 语义不变。
- [x] FR-010：更新 `dashboards/advantagescope/vision.json`——删 `ResidualMeters`，加 `Connected`/`Decision`/`Healthy`；Boolean 放 `discreteSources`（stripes），不放 `leftSources`（line）。
- [x] FR-011：全局搜索确认未新增 Alert/CalibrationPresent/ConstrainedHeadingFree/lastAcceptedByCamera（Vision 原有 stale Alert 未改，不宣称不存在 Alert）。

## 阶段 5：测试与验证（FR-013、FR-015、FR-016、FR-017）

- [x] FR-013：`FrameObservationTest` 新增 CONSTRAINED 质量筛选与 `independentHeading` 标记用例（无枚举序列化恢复测试；枚举恢复证据来自本次实际 REPLAY）。
- [x] FR-013：REPLAY 验证 CONSTRAINED 帧恢复后 `independentHeading=false` 走 yaw std=1e6 仅融合平移；新枚举 REPLAY 行为实测（枚举恢复证据来自本次实际 REPLAY）。共同完整周期 18 字段比较 0 差异，3174 独立帧恢复；源日志残尾 1 末周期（仅 Timestamp/RealOutputs/Vision/Decisions/Localization/FusedPose，无 Frames/Odometry 输入）REPLAY 未处理，结果 JSON 明确报告。yaw std=1e6 证据为 Vision 交付 `hasHeading=false` 断言 + `Localization.fuseObservation` 代码使用 1e6；单测未直接量到 yawStd=1e6，日志未记每观测 yaw std。
- [x] FR-013/T 补齐（归入现有 T 编号或少量子案例，不过度铺测试）：
  - MultiTag 无历史航向仍能 disabled 初始化（`suitableForInitialization` 多 Tag 规则不读 headingBuffer）。
  - MultiTag 长期独立 yaw 修正（MultiTag 成功 `independentHeading=true` 不被 Constrained 覆盖）。
  - 无 MultiTag 但两个已知 Tag 可参与 Constrained（native 支持 1～10 Tag）。
  - 未知/重复 ID 最终不能 Published（`countValidTags` 返回 0 → `tagCount=0` → `rejection` NoTags）。
  - 歧义 -1 无可用 seed（不回填为 0，不进 seed 候选）。
  - 缺 matrix 与缺 dist 分别测试（`getCameraMatrix` empty 与 `getDistCoeffs` empty 分别跳过 Constrained）。
  - 缺 seed（无 finite 且 ≥0 歧义候选）跳过 Constrained。
  - 断连→重连且无 Tag 时已测：无观测不发布、SIM 启动 `Connected` false→true（`inputs.connected[i]` 与 `Vision/Healthy` 分离）。
  - [ ] T10 未完成：运行中断连→重连无 Tag 场景未覆盖（仅启动过程 Connected false→true，非运行中断连）。
  - 关联 yaw 仅融合平移（CONSTRAINED `independentHeading=false` → `Localization.fuseObservation` yaw std=1e6）。
  - NaN/Infinity 歧义目标不进入 seed，正常候选仍可 Constrained（r3 修正补充）。
- [x] FR-015：`./gradlew build` 通过（Spotless + 编译 + 现有测试 + 新测试 + JNI 桌面加载）。
- [x] FR-016（静止）：`HALSIM_EXTENSIONS=... ./gradlew run -Dfrc.sim.seed=6766 -Dfrc.sim.pose=2.5,2,0` SIM 静止运行；/DriverStation/Enabled 整运行 false，GroundTruth 静止 (2.5,2,0)。独立帧 3174：MultiTag2116、可靠PnP7（启动内参/航向未可见阶段）、Constrained1051（全单 Tag、全部 independentHeading=false）。按 (cameraIndex,sequence,captureTime) 去重对每个 captureTime 插值 GroundTruth；1051 帧全对齐，alignmentMissing0；p50=.000813m、p95=.001745m（1.745mm）、max=.002722m。r3 ≥20/p95≤.15m 静止数值门槛达成。Connected 三相机启动 false→true、Healthy false→true 逐项一致。不能推广实车误差或运动表现。
- [ ] FR-016（运动）：T17 运动场景未覆盖。MAC_LOCKED_USE_NOT_READY:timed_out，官方 DS 运动输入未操作；真实相机断连/重连、实车误差/CPU耗时/Windows/Linux/部署未实测。T10 运行中断连→重连无 Tag 未覆盖（仅启动过程 Connected false→true）。

## 阶段 6：核对与交付

- [x] 核对最终 diff 与 FR 一一对应。
- [x] 核对无三目内联、无用防御代码、无旧数据回填、无兼容层；边界校验集中在 `tryConstrained` 与 `rejection`。
- [x] 核对文件顶部中文说明、import 顶层。
- [x] 视觉 AGENTS/logging/calibration 文档按本需求更新（删 `commissioned` 说明、加 Constrained 与 Connected 说明，calibration.md 第1节相机默认接入），不改其他机构开关。
- [x] 完成 `report.md`（实现/测试/运行/限制；静止数值与 REPLAY 已实测、运动/实车未覆盖）。

不提交、不推送、不合并、不部署为权限约束，非未完成实施 task。
