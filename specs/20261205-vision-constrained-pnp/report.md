# 视觉 Constrained SolvePnP 实施报告

状态：**实现和可运行验证完成，运动/实车仍未覆盖**。approved r3 与行为门槛不改；不提交、不推送、不合并、不部署（权限约束）。

分支：`feature/vision-constrained-pnp`；基线 commit `e57e5742d01d1a5fbd05a9484b529c42b03d1ed7`。

## 1. 实现

- 删除 `VisionConfig.Camera.commissioned`；三台相机默认接入，断连由逐相机 `Connected` 展示。
- `FrameObservation.SolveStrategy` 追加 `CONSTRAINED`；新增 `CameraCalibration(Matrix<N3,N3>, Matrix<N8,N1>)` record 与 `Solver.calibration` 参数（不增 `samplePose`）。
- `tryConstrained`：收集已知 Tag → 逐 Tag 4 有限角点 → 取内参（matrix/dist 任一 empty 返回 null）→ 取曝光航向 → 选 seed（finite 且 ≥0 歧义、seedPose finite、歧义最低/Tag ID 升序；-1/NaN/Infinity 不进候选）→ `resetHeadingData` → `estimateConstrainedSolvepnpPose(headingFree=false, 1.0)`。empty + 可靠 seed → SINGLE_TAG_PNP；empty + 高歧义 seed → 不接受。
- `rejection()` 的 `WeakSingleTag` 例外含 `CONSTRAINED`；有限值/时间/tagCount/场地/高度筛选仍生效。
- `VisionIOPhotonVision` 构造 Solver 传入 `camera.getCameraMatrix()/getDistCoeffs()` 回调；`VisionAssembly` 不增 `samplePose`。
- `Vision.updateInputs` 逐相机输出 `Vision/<camera>/Connected`；`dashboards/advantagescope/vision.json` 删 `ResidualMeters`，加 `Connected`/`Decision`/`Healthy`。
- 未新增 Alert/CalibrationPresent/ConstrainedHeadingFree/lastAcceptedByCamera；Vision 原有 stale Alert 未改，不宣称不存在 Alert。

## 2. 测试

- `./gradlew spotlessApply` + `./gradlew build` 通过（Spotless + 编译 + 全部测试 + JNI 桌面加载）。完整 **82 tests/0 failures/0 errors/0 skipped**；其中 `FrameObservationSolverTest` 22 tests。
- `FrameObservationSolverTest` 22 tests/0 failures/0 errors/0 skipped。本轮修正：
  - `missingCameraMatrixSkipsConstrained`/`missingDistCoeffsSkipsConstrained` 补充两边 present/empty 断言：发布 distortion 后立即断言 `getCameraMatrix().isEmpty()` 与 `getDistCoeffs().isPresent()`；发布 intrinsics 后断言 `getCameraMatrix().isPresent()` 与 `getDistCoeffs().isEmpty()`，确保真正单边缺失而非发布未生效。
  - `multiTagIndependentHeadingNotOverriddenByConstrained` 改为同 solver（偏置历史航向 MULTI_TAG_YAW+1.0）递增时间两帧：第一帧 time=1.0、第二帧 time=1.02，均用 `multiTagResult(field,camera,...,MULTI_TAG_ROBOT_POSE,targets)` 生成；两帧都断言 MULTITAG、`independentHeading=true`、tagCount=2、yaw `equals(MULTI_TAG_YAW,1e-9)`，证明持续独立航向不读入偏置。
  - MultiTag 两案例改用真实 `MultiTargetPNPResult(PnpResult(best, 0.0), List<Short> ids)`，`best` 为合法 robotPose+cameraTransform 推得的场地→相机 Transform3d；采用协调者核实的 Tag3/4 与 robotPose=(9.3118646,4.2124376,0,0)，不扫描 1/2 制造无效场景。
  - `missingCameraMatrixSkipsConstrained`/`missingDistCoeffsSkipsConstrained` 改为真实 IO 边界：隔离 NetworkTableInstance + 真实 PhotonCamera（CameraQueue 子类只替换 getAllUnreadResults/isConnected），分别只发布 cameraIntrinsics(9项) 或 cameraDistortion(8项)，经真实 `VisionIOPhotonVision.updateInputs` 得到可靠 SINGLE_TAG_PNP 回退；删除原 `photonCameraGetCameraMatrixAndDistCoeffsReturnEmptyWithoutNtData` 重复假案例。
  - 恢复 `badCornerCountSkipsConstrained`：`minAreaRectCorners=CORNERS`(4 项) + `detectedCorners`=3 项（官方构造器仅 assert minAreaRect==4，detectedCorners ≤8 直存）；断言回退 SINGLE_TAG_PNP。修正原错误注释。
  - `duplicateTagIdsProduceNoTags` 改用带 MultiTag 元数据的结果，targetsUsed 含重复 ID → countValidTags 返回 0 → assert tagCount=0/rejection NoTags 终态。
- 其余单元测试（VisionTest/VisionSimTest/VisionTagInputsTest/PhotonPhysicsSimTest/FrameObservationTest/RobotIdentityTest/RobotVisualizerTest 等）全部通过。

## 3. 运行（SIM 静止 + REPLAY）

### 3.1 SIM 静止

- 命令：`HALSIM_EXTENSIONS="$PWD/build/jni/release/libhalsim_ds_socket.dylib" ./gradlew run -Dfrc.sim.seed=6766 -Dfrc.sim.pose=2.5,2,0`。
- 源日志 [`../../logs/akit_26-12-05_18-28-03.wpilog`](../../logs/akit_26-12-05_18-28-03.wpilog)，seed6766，macOS WPILib2027alpha8，RobotMode SIM、HardwareConfigured false；`/DriverStation/Enabled` 整运行 false，GroundTruth 静止 (2.5,2,0)。
- 未关闭 MultiTag、无 fake 观测，复用真实 IOPhotonVision/SIM NT 发布内参。
- 独立帧 3174：MultiTag 2116（4Tag 1058、3Tag 1058，全 independentHeading=true）、可靠 PnP 7（启动内参/航向未可见阶段）、Constrained 1051（全单 Tag、全 independentHeading=false）。
- 按 (cameraIndex,sequence,captureTime) 去重，对每个 captureTime 插值 GroundTruth；1051 帧全对齐，alignmentMissing=0。
- 静止误差：p50=0.000813 m、p95=0.001745 m（1.745 mm）、max=0.002722 m。
- r3 ≥20/p95≤0.15 m 静止数值门槛达成。**不能推广实车误差或运动表现**。
- Connected：三相机启动 false→true、Healthy false→true，输入 `Connected` 与三个输出逐项一致。此启动过程非运行中断连→重连无 Tag 证据。

### 3.2 REPLAY

- 命令：停 SIM 后 `AKIT_LOG_PATH="$PWD/logs/akit_26-12-05_18-28-03.wpilog" ./gradlew run`。5 秒 BUILD SUCCESSFUL、RobotMode REPLAY、HardwareConfigured false。
- 产物 [`../../logs/akit_26-12-05_18-28-03_replayed.wpilog`](../../logs/akit_26-12-05_18-28-03_replayed.wpilog)。官方 RobotPy2027.0.0a8 wpilog/wpistruct 解析，FrameObservation 实际 109 bytes，solve int32。
- 全部 Frames 输入 2109 变化记录一致，3174 独立帧恢复。
- 共同完整周期范围（最后 timestamp 2530957245359000）18 字段比较 0 差异，包括 Frames/Connected/Cameras/TagIds/TagCameraIndices/DroppedFrames、逐相机 Connected/Decision、Healthy、Vision/Decisions、Localization 逐相机 Decision、AcceptedVision(1053 变化记录)。
- 残尾：停止 SIM 造成源日志多 1 个不完整末周期 timestamp 2530957255758000，仅 Timestamp、RealOutputs/Vision/Decisions 和 Localization/FusedPose，无对应 Frames/Odometry 输入；REPLAY 未处理该残尾。初次全文件比较 Vision/Decisions 因此 1 差异；定位后按共同完整周期比较一致，残尾在结果 JSON 明确报告，不改源日志、不静默隐藏。
- 位姿一致性（与上述 18 字段 0 差异分开说明）：协调者补读本次源日志与 REPLAY raw 日志，官方 RobotPy SDK 按共同周期比较 `Localization/FusedPose` 与 `OdometryOnly`，各 3511 周期，最大平移差 0 m、最大 yaw 差 0 rad；比较截至 timestamp 2530957245359000，残尾仍单独报告，没有隐藏。证据 `vision-constrained-replay-pose.json`。
- T14 记本次完整周期帧恢复/重算一致，有上述残尾限制。yaw std=1e6 的证据为：Vision 交付 `hasHeading=false` 断言（CONSTRAINED 帧 `independentHeading=false`）+ `Localization.fuseObservation` 代码对无航向观测使用 1e6；单测未直接量到 yawStd=1e6，实际日志未记录每观测 yaw std。

## 4. 限制与未覆盖

- **运动未覆盖**：MAC_LOCKED_USE_NOT_READY:timed_out，已异步请求解锁，用户尚无回复；官方 DS 运动输入未能操作，T17 运动场景未覆盖。
- **实车未覆盖**：真实相机断连/重连、实车误差/CPU耗时/Windows/Linux/部署未实测，不能写通过。
- **T10 部分覆盖**：启动过程 Connected false→true 已观测；运行中断连→重连无 Tag 证据未覆盖。
- 静止数值门槛达成不等于运动/实车验收通过；0.15 m 无"现有航向辅助同场景基线"实测对比。
- 没有严重 vendor 兼容失败，无 vendor 修改，无提交/合入。所有本任务 SIM/REPLAY 进程已停止。

## 5. 证据

报告位于 `specs/20261205-vision-constrained-pnp/`，证据用可点击相对链接（`../../` 回到仓库根）：

- 源日志：[`../../logs/akit_26-12-05_18-28-03.wpilog`](../../logs/akit_26-12-05_18-28-03.wpilog)、REPLAY 产物 [`../../logs/akit_26-12-05_18-28-03_replayed.wpilog`](../../logs/akit_26-12-05_18-28-03_replayed.wpilog)
- [SIM运行日志](../../.trae/vision-constrained-evidence/vision-constrained-sim.log)、[REPLAY运行日志](../../.trae/vision-constrained-evidence/vision-constrained-replay.log)
- [静止误差JSON](../../.trae/vision-constrained-evidence/vision-constrained-sim-measure.json) / [逐帧CSV](../../.trae/vision-constrained-evidence/vision-constrained-sim-measure.csv)（静止误差与策略计数）
- [连接与航向标记](../../.trae/vision-constrained-evidence/vision-constrained-health-heading.json)（Connected/Healthy 转换与 heading 标记）
- [回放字段比较](../../.trae/vision-constrained-evidence/vision-constrained-replay-compare.json)（共同完整周期 18 字段 0 差异 + 残尾报告）
- [回放位姿比较](../../.trae/vision-constrained-evidence/vision-constrained-replay-pose.json)（源日志与REPLAY逐项比较：FusedPose、OdometryOnly各3511周期，平移/航向差为0）
- [末周期残尾](../../.trae/vision-constrained-evidence/vision-constrained-replay-tail.log)
- [最终构建日志](../../.trae/vision-constrained-evidence/vision-constrained-final-build.log)、[格式化日志](../../.trae/vision-constrained-evidence/vision-constrained-final-spotless.log)、[JUnit统计](../../.trae/vision-constrained-evidence/vision-constrained-final-junit.json)

## 6. 剩余项

1. T17 运动场景：待 MAC 解锁后用官方 DS 使能驾驶经过 AprilTag，按曝光时刻 GroundTruth 对齐，须实际出现 Constrained 样本；r3 ≥20/p95≤0.15 m 运动门槛。
2. T10 运行中断连→重连无 Tag 场景实测（启动过程 Connected false→true 已观测，非运行中断连）。
3. 实车部署：相机内参 PhotonVision 网页标定、外参安装测量、实车误差/CPU耗时/跨平台验证，需用户授权。
