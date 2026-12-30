# 底盘规则

`Drive`（`subsystems/drive/`）是全工程唯一的底盘资源，负责融合位姿。驾驶速度请求走 `Drive.runVelocity`，转轮、锁轮与特性测试各有入口。命令通过 `requirements()` 声明占用 Drive。位姿、速度和健康状态的读取走 `PoseState`。Phoenix 生成的 `TunerSwerveDrivetrain` 只作设备后端，不注册成第二个 Mechanism。

## 请求如何变成轮组目标

- 手动、对位和沿线用 `runVelocity`。Drive 限制总平移与角速度，按 10 ms 离散化一次。IO 用 Phoenix `ApplyRobotVelocity` 解算轮组。

- 自动寻路和连续跟随用 `runSetpoint`。原生 Motion 根据本车模型、实测轮组和电压生成目标，IO 用 `ModuleRequest` 下发，不能再离散化或叠加轮力。
- 两路输出都检查底盘健康和禁用状态。回放在读入本拍日志后将电压恢复到模拟 HAL，供原生 Motion 读取。
- 位姿由 `Drive` 融合，读取只走 `PoseState`；Phoenix 内部位姿只作诊断，不当独立观测融合。

供电限制与速度请求独立。调度后 `Drive.writeOutputs()` 读 `PowerState`，行走与转向分别采用 `DriveConfig` 的供电上限。IO 在总线优化前设置电气信号频率，优化后核对 Supply。电流缺测不改里程计有效性。仅按组写 `CurrentLimitsConfigs`，保留原生打滑电流和转向标定。限流重同步不能清除设备复位停车故障。

## 高频输入

Phoenix DAQ 回调一次非阻塞刷新九路原始信号缓存，再把每个采样时刻的四轮位置、`RawHeading`、缓存转数和时间戳复制入队（最多 256 样本），主线程排空并记录。模块顺序固定 **FL / FR / BL / BR**，数组 sample-major 展平（每个采样时间后接四轮）。`Drive.readInputs()` 记录输入后调用 `DrivePoseEstimator.update`，按采样时刻更新里程计。此时仍在输入阶段，等视觉融合后才发布，见[主循环](../../../../../../../ARCHITECTURE.md#2-主循环)。

- `sampleValid`：该采样位置观测是否可用于控制。
- `sampleRawValid`：该采样的缓存转数/时间是否可用于标定。
- 两者含义不同，不能混用。

## 位姿估计

`DrivePoseEstimator`（包内私有）由 `Drive` 创建，是融合的唯一实现。`Drive` 对外提供 `resetPose()`、`addVisionObservation()`、`sampleHeading()`、`rawHeading()` 和 `publishState()`；位姿、速度和健康状态不从 `Drive` 读取。

- `Vision.updateInputs()` 在两次检测之间调用一次 `Drive.publishState()`。本周期的里程计和视觉融合都已完成，`Drive` 把 `PoseState.Snapshot`（位姿、速度、最新采样时刻、健康与精确标志、纯里程计位姿、质量）交给 `PoseState`。读取和融合过程中不发布。若在调度阶段调用 `resetPose()`，则立即再发布一次。
- `PoseState`（`robotstate/` 包，由 `RobotContainer` 创建）是位姿、速度、健康状态和预测的唯一读取入口。它保存最新快照和估计器的只读采样方法。`getPoseAt` 只读已发布时段的历史，重置后旧曝光无效。位姿的状态日志由它在收到快照时记录，每周期一条：`RobotState/Pose/FusedPose`、`OdometryOnly`、`Quality`、`Healthy`、`Precise`。融合过程的诊断留在 `Drive`：`RejectedSamples`、`AcceptedVision`、`Vision/<相机>/Decision`。
- `Drive.sampleHeading()` 直接取曝光历史位姿的旋转。视觉求解需要发布前的航向，直接读 `PoseState` 会拿到上次发布的结果。
- 在主线程按采样时刻积分原始轮组 / `RawHeading` 里程计，再按曝光时刻融合视觉。估计器内的历史只供视觉融合和航向辅助使用。
- 同一周期先更新里程计、再融合视觉：视觉按曝光时刻取历史位姿，历史里必须已有本周期的轮组批次。顺序由 `beforeScheduler()` 的调用顺序保证。`Vision` 读取输入时调用 `Drive.addVisionObservation`，`Drive` 不缓存视觉观测。
- `AprilTagDetector` 负责逐相机去重与乱序拒绝，跨相机按**曝光时刻**排序后送入。估计器检查重置和历史范围，不再逐相机去重。同一次读取中，曝光时间相同的观测整组送入。普通融合逐相机进行，累计确认只算一次。
- 历史缓冲由 `updateSamples` 按采样时刻追加，**不在视觉融合后回填重同步**；历史查询返回处理时刻位姿（含此前视觉修正）。过期帧超出历史范围即无法融合，不另设照片年龄上限。
- 多标签、优质单标签和普通可靠单标签的独立解都按标准差融合位置与朝向。航向来源为 `ASSISTED` 的解 只修正平移，航向标准差置 1e6。分类由[视觉侧](../vision/AGENTS.md#求解约定)随观测传入。
- `FieldPoseConfirmation` 在里程计健康时确认场地位置和朝向。多标签和优质单标签各自累计曝光次数与跨度，失联或重置清理累计。确认阈值只决定是否允许精确对位。已通过视觉筛选且有历史可对齐的观测仍可修正位置。
- 确认前先读融合前的曝光历史，核对同组全部优质独立单标签和多标签。任何一项超差就中断累计，全部吻合优先计多标签。已确认且里程计健康时保持许可。运行中使用加权融合，不自动重置或重启命令。
- 显式重置可直接确认。禁用时若有新鲜多标签，优先用平移标准差最小的多标签核对同组证据，平手按相机逻辑名选。吻合才初始化，冲突则仅融合。禁用时也可用优质单标签持续确认。阈值与排查见[定位导读](../../../../../../../docs/guidance/localization-walkthrough.md#8-健康与质量)。
- `Drive.resetPose` 清理估计历史并即时发布新的估计。IO 没有搬车接口。设备、物理位置和在途相机帧继续按原来的时钟运行。
- 历史查询越界或过期返回缺值。
- 预测由 `PoseState.predict(horizon)` 提供：用最新速度做恒定速度 SE(2) 积分，返回“当前时刻 + 前瞻时间”的位姿，输入年龄计入外推时间，最长前瞻 250 ms。预测输出**不写回估计器或状态**；不可用、前瞻越界或输入超过 100 ms 时返回空。

改融合或时间逻辑后，跑位姿估计 / 视觉测试（`DrivePoseEstimatorTest`、`FieldPoseConfirmationTest`、`VisionTest`、`VisionFrameTest`、`PhotonFrameAdapterTest`、`LimelightFrameAdapterTest`、`MixedVisionTest`）；改发布或读取路径后按[全局状态规则](../../robotstate/AGENTS.md#改动后验证)跑 `DriveStatePublishTest`、`PoseStateTest` 及受影响的消费方测试。仿真误差对照同次运行的物理真值 `Simulation/GroundTruth`。参与融合的相机不能独立证明融合准确，仿真也不能证明实车精度。

## 安全边界

断连、设备重启、样本过期或位姿估计不可用时，`beforeScheduler()` 末尾的 `Drive.stopIfUnhealthy()` 停止输出，辅助与自动命令据此退出。`stop()` 和 `resetPose()` 都会清空上次的轮组目标。下次 `runVelocity()` 从实测速度和轮组状态重新起步。

## 改动后验证

- A/B 使用各自生成的 DrivetrainConstants 和四角模块参数。`DriveAssembly.modules` 按 FL/FR/BL/BR 为当前装配复制，防止原生装配修改共享对象。只在 SIM 的副本中去掉机械耦合。
- `generation/ctre/` 下的 `swerve.json` 和 `swerve-b.json` 分别对应 `TunerConstants6766` 和 `TunerConstants12429`。`python3 scripts/generate_swerve.py` 会重生成两份。官方结构不手改，增益和极速等人工标定值会被覆盖，生成后逐车核对并恢复。
- 行走和转向都使用 `TunerConstants` 的电压闭环。[DriveAssembly](DriveAssembly.java) 核对车型和输出单位，原生模块应用本次装配副本的增益。[DriveIOPhoenix](DriveIOPhoenix.java) 在运行中检查信号、反馈模式、掉线、复位和供电。响应前核对本车参数及启动报错，程序不逐台比对 Slot0。限流由 `TalonFXPower` 独立读取基线。REPLAY 不创建设备。
- 轮径命令每拍在发令前取同批四轮和航向。分轴响应试验与八个电压辨识入口独立，实车和 SIM 共用启动与停车条件。逐台核对[反馈时效](../../../../../../../docs/reference/logging.md#分轴反馈)和[停车与回退](../../../../../../../docs/guidance/drive-validation.md)。
- SIM 的 `DriveIOSim` 继承 `DriveIOPhoenix`，仅提供本车驱动、转向、编码器和 Pigeon 的模拟端。调整装配或升级 Phoenix 时按[仿真轮组的耦合比](../../../../../../../docs/guidance/ctre-integration.md#仿真轮组的耦合比)复核副本、安装方向和纯转舵回归。
- 改物理模型（质量、轮径、传动比等）：核对 `Drive.getRobotConfig()`、跟随制动与轮组约束并复测寻路；共享轮组几何只从 CTRE 产物读取。
- 改真实 IO 接口：普通桌面测试之外，还要在对应 Windows/Linux 环境及实车验收 CAN、固件与精度。

相关：[子系统 AGENTS](../AGENTS.md)（共用开发规则，本文件不复制）、[根 AGENTS](../../../../../../../AGENTS.md)、ARCHITECTURE、`docs/guidance/calibration.md`、`docs/reference/logging.md`、[CTRE 电机使用手册](../../../../../../../docs/guidance/ctre-motor-best-practices.md) · [CTRE 底盘接入](../../../../../../../docs/guidance/ctre-integration.md)。改 native Swerve 信号设频/optimize、控制请求（含 Follower/MM/FOC/timesync）或设备间依赖边界，按子系统 AGENTS 设备文档节读电机手册；改生成输入/`TunerConstants`/native 装配/`DriveConfig` 生成物投影/轮组极速/底盘标定参数回写、或同步整车物理模型，按设备文档节读接入指南或两文，方案设计前完整读。
