# 调研记录

记录 PhotonVision 官方 API、三队源码与本项目实现的差异。每项含仓库、commit、文件/关键符号、一手证据、采纳/不采纳理由。

## 1. PhotonVision 官方 API（commit 36248706）

### 1.1 estimateConstrainedSolvepnpPose

- 仓库：PhotonVision/photonvision；commit `36248706`。
- 文件：`photon-lib/src/main/java/org/photonvision/PhotonPoseEstimator.java`（本地副本 `/tmp/frc-photonpose-36248706.java`）。
- 关键符号：`estimateConstrainedSolvepnpPose(PhotonPipelineResult, Matrix<N3,N3>, Matrix<N8,N1>, Pose3d seedPose, boolean headingFree, double headingScaleFactor)` 第 359-402 行。
- 一手证据：
  - 第 366-368 行：`shouldEstimate` 失败（无目标或时间戳<0）返回 empty。
  - 第 370-380 行：`headingFree=false` 时用 `headingBuffer.getSample(time)` 覆盖 `seedPose` rotation。
  - 第 381-392 行：无条件调用 `VisionEstimation.estimateRobotPoseConstrainedSolvepnp(...)`，第 391 行 `headingBuffer.getSample(cameraResult.getTimestampSeconds()).get()`——即使 `headingFree=true` 也必须有航向样本，否则抛 `NoSuchElementException`。
  - 第 393-401 行：`pnpResult` 存在时返回 `EstimatedRobotPose(best, timestamp, cameraResult.getTargets(), CONSTRAINED_SOLVEPNP)`，`best = Pose3d.ZERO.plus(pnpResult.best)`（field-to-robot）。
- 采纳：是。本 spec 据此设计 `tryConstrained`，并强制调用前 `heading.apply(time)` 成功。

### 1.2 estimateRobotPoseConstrainedSolvepnp

- 文件：`photon-targeting/src/main/java/org/photonvision/estimation/VisionEstimation.java`（本地副本 `/tmp/frc-visionestimation-36248706.java`）。
- 关键符号：`estimateRobotPoseConstrainedSolvepnp` 第 178-273 行。
- 一手证据：
  - 第 196-211 行：收集 `fieldTagIds` 中的已知标签角点；空或 `corners.size() % 4 != 0` 返回 empty。
  - 第 217 行：`OpenCVHelp.undistortPoints(cameraMatrix, distCoeffs, points)` 去畸变。
  - 第 220-222 行：`robot2cameraBase` wpilib→opencv 坐标系旋转矩阵。
  - 第 250-264 行：调用 `ConstrainedSolvepnpJni.do_optimization(headingFree, nTags, cameraCal, robotToCamera, {x,y,yaw}, field2points, point_observations, gyroθ, gyroErrorScaleFac)`。
  - 第 266-272 行：`ret == null` 返回 empty；否则 `pnpresult.best = new Transform3d(new Transform2d(ret[0], ret[1], new Rotation2d(ret[2])))`（z=0, roll=0, pitch=0）。
- 采纳：是。确认 Constrained 返回平面位姿（z=0），符合 swerve 地面假设。

### 1.3 ConstrainedSolvepnpJni.do_optimization

- 文件：`photon-targeting/src/main/java/org/photonvision/jni/ConstrainedSolvepnpJni.java`（本地副本 `/tmp/frc-ConstrainedJni-36248706.java`）。
- 签名：`static native double[] do_optimization(boolean heading_free, int nTags, double[] cameraCal, double[] robot2camera, double[] x_guess, double[] field2points, double[] point_observations, double gyro_θ, double gyro_error_scale_fac)`。
- 证据：返回 `double[]{x, y, yaw}` 或 `null`（失败）。`cameraCal = {fx, fy, cx, cy}`。支持 1～10 Tag，超过返回失败。最多 100 主优化迭代，遇发散/不良 LDLT/局部不可行会失败；到 100 迭代上限直接 return x，**Optional 成功 ≠ 收敛/精度保证**。
- 采纳：是。`headingScaleFactor` 仅在 `headingFree=false` 时影响代价（native 层），但 Java 层无条件读 headingBuffer。

### 1.4 PhotonCamera 内参 API

- 文件：`photon-lib/src/main/java/org/photonvision/PhotonCamera.java`（本地副本 `/tmp/frc-PhotonCamera-36248706.java`）。
- 关键符号：`getCameraMatrix()` 第 491-503 行返回 `Optional<Matrix<N3,N3>>`；`getDistCoeffs()` 第 505-511 行返回 `Optional<Matrix<N8,N1>>`。
- 证据：从 `cameraIntrinsicsSubscriber` / `cameraDistortionSubscriber` NT 条目读取；内参长度 9、畸变长度 ≤8。库自身补零高阶系数，无需项目自建补零/兼容。
- 采纳：是。`VisionIOPhotonVision` 构造 Solver 时传入内参回调调用这两个方法。

### 1.5 PhotonCameraSim 内参发布

- 文件：`photon-lib/src/main/java/org/photonvision/simulation/PhotonCameraSim.java`（本地副本 `/tmp/frc-PhotonCameraSim-36248706.java`）。
- 关键符号：`submitProcessedFrame(result, receiveTimestamp)` 第 687-718 行。
- 证据：第 713-714 行 `ts.cameraIntrinsicsPublisher.set(prop.getIntrinsics().getData(), receiveTimestamp)` 与 `ts.cameraDistortionPublisher.set(prop.getDistCoeffs().getData(), receiveTimestamp)`。**同时发布** intrinsics、distortion、heartbeat。首次读取可能先有 result 而矩阵尚未可见，IO 边界须明确缺数据行为。
- 采纳：是。SIM 内参经 NT 发布，读取端同入口 `getCameraMatrix/getDistCoeffs`。不新增 sim-only 求解路径。

### 1.6 OpenCVHelp.undistortPoints 归一化坐标修正

- 文件：`photon-targeting/src/main/java/org/photonvision/estimation/OpenCVHelp.java`（本地副本 `/tmp/frc-opencvhelp-36248706.java`）。
- 关键符号：`undistortPoints(cameraMatrix, distCoeffs, points)`。
- 证据：调用 OpenCV `undistortImagePoints`，**输出仍是去畸变后的像素**（非归一化坐标）。随后 native wrapper 在 `ConstrainedSolvepnpJni.do_optimization` 内部转为 `(u-cx)/fx`、`(v-cy)/fy` 归一化坐标进入代价函数。
- 采纳：是。**更正 r1"OpenCVHelp 已归一化"的描述**：归一化在 native wrapper，非 Java 层。代价函数使用归一化图像坐标误差，非原始像素误差。

### 1.7 VisionIOPhotonVision.updateInputs 线程模型

- 文件：`src/main/java/frc/robot/subsystems/vision/VisionIOPhotonVision.java`（本项目源码）。
- 证据：`updateInputs(VisionIOInputs inputs)` 由 `Vision.updateInputs` 在主线程同步调用，`Solver.solve` 在其内同步执行。无独立 IO 线程。
- 采纳：是。Constrained 在 `Solver.solve` 内同步调用，不新增线程或异步设备路径。

### 1.8 headingScaleFactor 单位与 ±π 边界

- 文件：`/tmp/frc-casadi-costs-36248706.py` 第 15、69-78 行；`/tmp/frc-casadi-wrapper-36248706.cpp` 第 65-86、168-172、226-361 行。
- 证据（代价函数形式已从实际脚本/CPP 核实）：
  - 地面假设 robot_z=0，roll/pitch 固定，决策变量 x/y/yaw。
  - 目标代价是所有去畸变后**归一化图像坐标误差平方和**加 `headingScaleFactor*(gyroYaw-robotYaw)^2`。
  - `headingScaleFactor` **不是米或角度标准差，也不是以原始像素为单位**；是归一化图像误差与 yaw 弧度误差的相对权重。**1.0 是未调参的候选相对权重，不自动使两类代价同量级**——实际量级关系取决于角点几何与航向偏差，须 SIM 验证。
  - yaw 误差是**直接相减，没有 angleModulus**；需测 ±π 边界。
- 采纳：是。初始 1.0 为候选值；不照抄任意"999999"融合参数，不引用无依据的"1e-2"数值。±π 边界验证见 test-plan FR-014（两侧曝光航向连续性，非仅不崩溃）。

### 1.9 官方测试 testConstrainedPnpOneTag

- 文件：`photon-lib/src/test/java/PhotonPoseEstimatorTest.java`（本地副本 `/tmp/frc-PhotonPoseEstimatorTest-36248706.java`）。
- 关键符号：`testConstrainedPnpOneTag` 第 860-943 行。
- 证据：构造 3x3 cameraMat（fx=399.375, fy=399.167, cx=319.5, cy=239.5）与 8x1 distortion（全 0）；第 936 行 `estimateCoprocMultiTagPose(result)` 取种子；第 937 行 `addHeadingData(timestamp, Rotation2d.ZERO)`；第 939-940 行 `estimateConstrainedSolvepnpPose(result, cameraMat, distortion, multiTagEstimate.get().estimatedPose, true, 0)`。
- 采纳：是。确认 `headingFree=true` 传 `headingScaleFactor=0`，且必须先 `addHeadingData`。本 spec 仅用 `headingFree=false`（传 1.0），但仍须注入曝光航向。官方测试仅验证能执行/打印，**不能当精度实证**。

### 1.10 estimateCoprocMultiTagPose（现有路径，确认不读 headingBuffer）

- 文件：同 1.1，第 413-431 行。
- 证据：仅读 `cameraResult.getMultiTagResult()` 与 `robotToCamera.inverse()`，不调用 `headingBuffer`。
- 采纳：确认 MultiTag 路径不受 Constrained 新增 heading 注入影响。**MultiTag 成功直接返回 `independentHeading=true`，不被 Constrained 覆盖**；保留首帧多 Tag 自动初始化与长期独立航向修正。

## 2. 三队参考源码

### 2.1 Team254 / 2025

- 仓库：Team254/FRC-2025-Public；commit `ae1aa582b1cadb8462e6cb90718880d11a8f42b1`。
- 文件：`src/main/java/com/team254/frc2025/subsystems/vision/VisionSubsystem.java`。
- 关键符号：`processCamera` 第 169-215 行、`fuseWithGyro` 第 217 行起。
- 证据：第 180-211 行，优先 `processMegatagPoseEstimate`；MegaTag 不可用时 `fuseWithGyro` 用陀螺仪辅助；`AcceptMegatag`/`AcceptGyro` 布尔记录选择。未调用 Constrained。
- 采纳：不采纳具体实现。实际借鉴点：254 在 MegaTag 不可用时转陀螺仪辅助的分支结构，与本项目现有顺序（可靠单 Tag PnP → 航向辅助 → 无解）同类。本项目不照搬 254 实现，也不称"替换 254 分支"；本项目保留现有 `estimatePnpDistanceTrigSolvePose`（Trig）路线，Constrained 是新增分支而非替换。

### 2.2 Team1678 / 2026

- 仓库：frc1678/C2026-Public；commit `0f403dd8f3ad1f7d0dbe0c1bd23b24c210f41677`。
- 文件：`src/main/java/frc/lib/io/vision/limelight/AprilTagLimelightCameraIO.java`。
- 关键符号：`updateGyro` 第 24-27 行、`getRobotPose` 第 32-49 行。
- 证据：第 25-26 行 `LimelightHelpers.SetRobotOrientation(name, drivePose.getRotation().getDegrees(), ...)`；第 34 行 `getBotPoseEstimate_wpiBlue_MegaTag2(name)`。Limelight MegaTag2，非 PhotonVision。
- 采纳：不采纳。硬件平台不同（Limelight vs PhotonVision）；但「注入定位朝向给相机端」的思路与本项目 `resetHeadingData` 注入曝光航向一致。

### 2.3 Team2910 / 2026

- 仓库：FRCTeam2910/2026CompetitionRobot-Public；commit `921c85bf725fbd9c488eb7d557e0e065640da095`。
- 文件：`src/main/java/org/frc2910/robot/subsystems/vision/VisionIOLimelight.java`。
- 关键符号：`calculateRobotPose(tagId, distance, horizontalAngle)` 第 162-197 行。
- 证据：第 166 行 `robotState.getFieldToRobotPose().getRotation()` 取定位 yaw；第 185-191 行用 `distance + angle` 反推平移，yaw 沿用定位。距离/角度/定位 yaw 反推位置，未用 Constrained。
- 采纳：不采纳。与本项目现有 `estimatePnpDistanceTrigSolvePose` 同类（距离+角度+航向）；Constrained 用角点优化替代该反推。

### 三队参考结论

三队硬件平台与独立航向语义不完全一致：254 用 MegaTag + 陀螺仪辅助；1678 用 Limelight MegaTag2（注入定位朝向给相机端）；2910 用 Limelight 距离+角度+定位 yaw 反推。三队均未使用 PhotonVision Constrained SolvePnP。本项目仅借鉴"注入定位朝向辅助解算"这一思路（与现有 `resetHeadingData` 注入曝光航向一致），不称三队"均同样视觉优先+航向辅助"，也不称本项目"替换 254 分支"；本项目保留现有 Trig 路线，新增 Constrained 分支位于 MultiTag 之后、可靠单 Tag PnP 之前。

## 3. 本项目现状与差异

### 3.1 FrameObservation.Solver

- 文件：`src/main/java/frc/robot/subsystems/vision/FrameObservation.java`。
- 现状：`Solver` 构造 `(Camera, Field, DoubleFunction<Optional<Rotation2d>> heading)`；`solve` 顺序 MultiTag → 可靠单 Tag PnP → 航向辅助 → NO_SOLUTION。无 Constrained 调用。
- 差异：新增 `calibration` 参数（**不增 `samplePose`**）；新增 `tryConstrained` 分支（仅 `headingFree=false`）。

### 3.2 VisionConfig.Camera.commissioned

- 文件：`src/main/java/frc/robot/subsystems/vision/VisionConfig.java`。
- 现状：`Camera` record 含 `boolean commissioned`；`combatA()/combatB()` 三台相机均 `commissioned=false`。
- 差异：删除字段；`buildCameras` 删跳过分支；默认启用全部相机。

### 3.3 VisionIOPhotonVision

- 文件：`src/main/java/frc/robot/subsystems/vision/VisionIOPhotonVision.java`。
- 现状：构造 `Solver(config, field, heading)`；`getAllUnreadResults` + `isConnected`。`updateInputs` 是主线程 `Vision.updateInputs` 同步调用。
- 差异：构造 Solver 传入内参回调（调用 `camera.getCameraMatrix/getDistCoeffs`）。不增 `samplePose`。

### 3.4 VisionAssembly

- 文件：`src/main/java/frc/robot/subsystems/vision/VisionAssembly.java`。
- 现状：`heading = drive.localization()::sampleHeading`；未传 `samplePose`。
- 差异：**不新增 `samplePose` 绑定**（协调者：新增跨全部相机构造器回调非本任务必需，优先用同帧单 Tag 视觉初值）。

### 3.5 Localization 融合

- 文件：`src/main/java/frc/robot/localization/Localization.java`。
- 现状：`fuseObservation` 第 185-200 行，`hasHeading=false` 时 yaw std=1e6。`samplePose` 方法存在但本任务不新增其跨相机构造器回调。
- 差异：不变。Constrained `headingFree=false` 结果经 `independentHeading=false` 走该路径。

### 3.6 SIM 生产端

- 文件：`src/main/java/frc/robot/subsystems/vision/VisionSimProducer.java`、`VisionIOPhotonVisionSim.java`。
- 现状：`SimCameraProperties.setCalibration(960, 720, Rotation2d.fromDegrees(100))`；`submitProcessedFrame` 经 NT。
- 差异：无。内参已由 `submitProcessedFrame` 发布，读取端同入口获取。

### 3.7 Dashboard

- 文件：`dashboards/advantagescope/vision.json`。
- 现状：视觉页"Vision residuals" tab 引用 `Localization/Vision/<camera>/ResidualMeters`，该字段在当前源码**已不存在**。
- 差异：删 `ResidualMeters` 引用，改为展示逐相机 `Connected`、现有 `Decision`、`Vision/Healthy`。不扩展其他布局。

## 4. 调研缺口

- **JNI 桌面执行已由独立 probe 验证（macOS 单 Tag 理想几何）**：代价函数形式已从实际 casadi 脚本（`/tmp/frc-casadi-costs-36248706.py`）与 wrapper（`/tmp/frc-casadi-wrapper-36248706.cpp`）核实（见 1.8），与 JNI 执行验证分开。在本 worktree 执行 `python3 .trae/native-probe/run_probe.py`（javac/java 返回 0，PhotonVision `dev-v2027.0.0-alpha-2-90-g36248706`，Temurin 25.0.2 macOS aarch64，native 取自标准 build `build/jni/release`，官方 RuntimeLoader 加载已提取 native，无 vendor patch/版本变化）。正面与斜视单 Tag：无 heading 返回 empty；有效 heading + 轻微偏移种子返回有限 Pose，平移误差约 0.00004 m / 0.00002 m。证据：`.trae/native-probe/REPORT.md`、`ConstrainedProbe.java`、`java.out`、`java.err`、`run.log`；协调者复跑 `/tmp/frc-vision-native-probe-final.log`。基线 build 62 tests/0 failure（此前已执行，非新行为验收）。这是官方 OpenCVHelp 生成的理想投影、零畸变、精确 heading、单 Tag 两视角，**只证明 JNI 可执行，不当作实车精度、融合精度或完整 SIM 验收**。
- **未由本 probe 验证的边界**：MultiTag、新 Solver 分支、真实内参 NT 往返、±π 连续性、噪声/延迟、REPLAY、完整 SIM、实车、Windows/Linux 均未由本 probe 验证。实车定位精度、实车内参标定、SystemCore 耗时、跨平台加载仍在本 spec 范围外。
- **native Optional 成功 ≠ 收敛/精度**：100 迭代上限直接 return x，未实测收敛性与平移对 seed 的依赖程度（理想几何 probe 的极小误差不代表实车或带噪 SIM 精度）。不夸大精度。
- **SystemCore 耗时**：官方称 roboRIO ≤2 ms，SystemCore 未实测。SIM 记录诊断，非硬门槛。
- **实车内参标定状态**：真实相机网页是否已标定未知；Constrained 自动降级，不发 alert。
- **新枚举 REPLAY 兼容**：`CONSTRAINED` 追加在枚举末尾，实际 WPILib 2027alpha8 StructGenerator.genEnum 按 ordinal 写 int32（4 字节），schema 包含全部名称/值；追加 CONSTRAINED 保持旧编号但描述变化。本次 REPLAY 已完成：3174 独立帧恢复，共同完整周期 18 个所选比较字段 0 差异，源日志残尾 1 末周期未处理、结果 JSON 明确报告残尾。比较为 18 个所选字段，非所有字段；不声称所有旧 schema 日志兼容，不声称 ordinal 兼容，不造兼容层。`FrameObservation` 结构体实际 109 字节（int32 cameraIndex + int64 sequence + 11×double + int32 tagCount + bool independentHeading + int32 solve = 4+8+88+4+1+4），证据由官方 RobotPy 2027.0.0a8 DataLogReader 实际读取 sim 日志 `/.schema/struct:FrameObservation` 得到（协调者已解码 2196 独立帧）。结果见 report.md。
- **三队参考**：三队硬件平台与独立航向语义不完全一致，均未使用 PhotonVision Constrained SolvePnP，无直接可借鉴实现。
