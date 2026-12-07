# 实施任务

r2 已批准范围全部完成，验收见 [report.md](report.md)。r3 由用户在 r2 验收 review 中明确指定并授权，按下列 r3 任务实施。

**r3 任务（用户 r2 review 授权，代码与构建/原生仿真验证完成，交用户验收）**

- [x] FR-003：`TunerConstants6766` `kDriveClosedLoopOutput` 回到 `Voltage`；driveGains 恢复基线转子单位实际值（kP=0.15965973333333333、kI=0、kD=0、kS=0.2568625、kV=0.12205576154074074、kA=0.008675472213333334）。steer 增益/几何/传动/ID/限流/极速不变。只改标定值与项目中文注释，不动官方生成结构。
- [x] FR-003：A/B `proLicensed=true` 及共用 `ModuleRequest.withEnableFOC(config.drive().proLicensed())` 保持不变。B 输出仍 Voltage。
- [x] FR-003：`MotorModels.create` 增加 `case "KrakenX44" -> DCMotor.getKrakenX44Foc(1)`；Falcon500/KrakenX60 FOC 数学参数不变。
- [x] `TunerConstants6766GainsTest` 改为验证四轮 Voltage 输出与基线转子增益；去除旧力矩初值/迁移/待验收叙述。
- [x] 通读当前 diff 内全部 Java 文件，清理项目注释（去防御性/来源叙事），保留真实职责/线程/单调时钟/相机NT/单位/关闭次序说明。
- [x] r3 构建：`JAVA_HOME=/Users/yuhao1118/.wpilib/2027_alpha7/jdk ./gradlew spotlessApply build` BUILD SUCCESSFUL in 10s；JUnit XML 合计 82 tests、0 failures、0 errors、0 skipped（本次 compileJava/compileTestJava/test 均执行）。日志 `/Users/yuhao1118/frc-workspace/frc-2027/.trae/glm-drive-review/build-r3.log`。
- [x] r3 原生测试：`TunerConstants6766GainsTest` 六条通过（四轮 Voltage 输出、完整基线增益、steer 增益、5.12 极速、A/B proLicensed）；`DriveIOSimTest` 两条原生集成通过（非零摆放保持+resetPose 不移模型、Pro=true+闭环输出 Voltage+实际 ControlMode=VelocityVoltageFOC+sample-major 形状/时间递增+最新采样距单调时钟 <0.05s+1 m/s 四轮目标 0.8–1.2 m/s 跟踪+close 生命周期）；`PhotonPhysicsSimTest`/`VisionSimTest` 通过（三相机 NT 帧、场地图、NT 入口，非视频流播放验收）。
- [x] r3 注释核查：协调者全文复核 16 个改动 Java 文件；"未经/迁移/未测/未验证/非实车/review/待验/初值/理论上"扫描无命中；`git diff --check` 通过。DriveConfig.combatB Javadoc 与 MotorModels 文件头旧防御性语言已改客观职责/支持列表。
- [ ] r3 GUI 标准场景（straight/arc/cancel）：本轮桌面操作工具被停止，未重跑。保留 r2 真实结果与截图，归属 r2，不标 r3 通过。
- [ ] r3 新 REPLAY：同因桌面工具停止未重跑。保留 r2 两次 REPLAY 结果，归属 r2。

## 阶段 1：Pro 与力矩控制配置（r2 历史）

- [x] FR-003：`DriveConfig.combatA()`/`combatB()` 的 `proLicensed=true`（用户要求），其他参数不改。
- [x] FR-003：`TunerConstants6766` A `kDriveClosedLoopOutput=TorqueCurrentFOC`；drive gains 按电流单位（A）确定合理初值（KP=10/KS=1.5/KV=0），kV 不照搬电压反电动势项；steer 保持 Voltage。在 `ConstantCreator.withDriveMotorClosedLoopOutput()` 装配边界统一选择，不手改 native 结构。B（`TunerConstants12429`）不改。
- [x] FR-003：`MotorModels` 固定选 FOC 数学参数（A/B 均默认 Pro=true）；SIM 只用 CombatA（KrakenX60），B Falcon500 仅供 PathPlanner 配置，不经桌面 SIM 验证。

## 阶段 2：官方仿真推进（r2 历史）

- [x] FR-001/FR-002：`DriveIOSim extends DriveIOPhoenix`，复用 native drivetrain、信号订阅、DAQ 批次、`ModuleRequest`。
- [x] FR-002：极薄 `SimSwerveDrivetrain` 子类——仅从 `m_modules`/`m_kinem`/`m_lastAngle` 用 WPILib SE(2) 几何（`transformBy(twist.exp())`）记录当前位姿供相机/场地图；电机/传动/摩擦/反馈全部调用官方 final `update()`；不实现刚体/接触/轮力/打滑动力学。
- [x] FR-002：5 ms Notifier 后台推进唯一官方模型 + 发布只读位姿快照；主周期只读缓存；不调用 `drivetrain.updateSimState` 双重推进；battery 取 `RobotController.getBatteryVoltage()`。
- [x] FR-002：`DriveAssembly.simIO` 先解析 `frc.sim.pose` 再创建 native 设备（避免解析失败设备泄漏），初始 pose 传入构造器在启动 Notifier 前同时设置 modelPose/m_lastAngle/PigeonSimState raw yaw；不再传无用 clock。控制 `resetPose`/native `resetPose` 不移动模型参考。
- [x] FR-001：关闭生命周期——先 stop 并 close Notifier，再 `close` native IO；native DAQ 线程由 `close` 销毁；REPLAY 空 IO 不建设备。
- [x] 时间域缺陷修复：`DriveIOPhoenix` 构造器用 `Timer.getMonotonicTimestamp()` 夹取 Phoenix 时钟偏移，避免 `Logger.start()` 把 `Timer.getTimestamp()` 重定向到日志时钟后夹取窗口被冻结时间压扁。

## 阶段 3：视觉适配（r2 历史）

- [x] FR-004：`VisionSimProducer` 简化为官方 `VisionSystemSim` 对象适配；向 `VisionSystemSim.update` 提供当前模型位姿即可。删除自建 capture/deliver、历史复刻和 `SensorFaults` 故障注入；延迟用 `SimCameraProperties.setAvgLatencyMs(60)`/`setLatencyStdDevMs(0)`（旧 `SensorFaults.nominal` visionLatencySeconds=0.06 基线）。
- [x] FR-004：`VisionIOPhotonVisionSim`/`VisionAssembly` 适配当前模型位姿接口（`DriveIOSim.modelPose()` 供应）；不读 `SwerveDriveState.Pose` 或 `FusedPose` 生成观测。读取端 `Solver`/筛选/融合与 `FrameObservation` 契约不变。`VisionSimProducer` Javadoc 删除未 import 的 `DriveIOSim` 引用。

## 阶段 4：删除旧物理与测试调整（r2 历史）

- [x] FR-002：删除 `simulation/PhysicsWorld.java`、`simulation/SensorFaults.java`（文件已实际删除，不存在残留空壳）。
- [x] FR-006：`PhysicsWorldTest` 迁移为 `subsystems/drive/DriveIOSimTest`（旧 `simulation/PhysicsWorldTest.java` 已删除）。两条测试：非零初始摆放保持+resetPose 不影响模型+一次关闭；原生推进+ModuleRequest 发目标+Pro=true+TorqueCurrentFOC 电流+sample-major 数组+严格递增时间戳+轮速跟踪。不假定每 10 ms 固定 3 样本。
- [x] FR-006：`ModuleRequest` 构造已复制四轮目标与轮力数组为不可变快照，DAQ 只读，保持此边界。

## 阶段 5：标准验证（r2 历史）

- [x] FR-006：跑标准 build（`JAVA_HOME=/Users/yuhao1118/.wpilib/2027_alpha7/jdk ./gradlew spotlessApply build`），BUILD SUCCESSFUL，82 tests 全部 PASSED。日志 `/tmp/frc-drive-implementation/build-r2-verified.log`。
- [x] FR-006：跑 SIM straight/arc + 起点附近取消重跑，全部 SUCCESS 不回归。straight fused 0.0008 m/0.002°；arc fused 0.013 m/0.506°；取消 0.350 s 内速度降至 0.01 以下，重跑 SUCCESS。
- [x] FR-003：桌面观察 A drive `TorqueCurrentFOC` 速度跟踪，`DriveIOSimTest` 1 m/s 目标 ±0.2 m/s 断言通过；电流单位初值 KP=10/KS=1.5/KV=0 实际行为记录。
- [x] FR-004：相机 NT 发布正常，三相机 Connected=true，三台 raw/processed CameraPublisher 入口 connected=true，streams URL 已发布；视频流播放未验证（端口占用）。
- [x] FR-005：REPLAY 原始输入复现，straight 与 cancel+success 两次重放均不创建设备，控制重算 0 mismatch。
- [x] FR-007：代码检查确认控制 timesync 未启用（`ControlTimesyncFreqHz=0`）、无伪造 enabled；原生 DAQ 入口与时间戳验证通过（250 Hz 配置、桌面 233–244 Hz），不称控制请求同步。

## 阶段 6：文档与交付（r2 历史）

- [x] FR-001~004,007：同一任务更新根 `AGENTS`/`README`/`ARCHITECTURE`、subsystems `AGENTS`、drive/vision/localization AGENTS、`guidance/ctre-integration`/`development`、`reference/coordinates-config`/`logging`/`verification-scenarios` 中 `PhysicsWorld`/仿真边界叙述。日志键 `Simulation/GroundTruth`/`TrueVelocity` 保留，含义官方模型位姿；删除 `PhysicsSteps`/`Faults`/`ProducerDroppedFrames` 说明与入口。Choreo 资产本轮未改质量/惯量/几何，不重求解。
- [x] 完成 test-plan 全部验证，逐项记录实际结果。
- [x] 核对最终 diff，验收后填写 [report.md](report.md)，交用户 review。

### 已知限制（非阻塞）

- 偏离起点后直接重跑不保证成功：较晚取消后重跑返回 TIMEOUT，未改自动策略；标准场景限定起点附近取消重跑已通过。
- arc/cancel 源日志停进程时最后一周期写入不完整（arc 2、cancel 1 个数组形状差异，全部恰好最后 timestamp）；SDK JSON 单独统计排除后完整周期 0 错误。不修改源日志。
- 实车、Linux/Windows 桌面、CombatB 标定、control timesync 效果未验证（见 report §5）。
- r3 GUI straight/arc/cancel 与新 REPLAY 本轮桌面工具停止未重跑，保留 r2 结果与截图归属 r2。
