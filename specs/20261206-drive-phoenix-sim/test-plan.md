# 测试计划

范围：本次必需的模式、平台、场景与设备。普通测试和仿真在当前工作区执行；实车不在本次范围。本轮不做打滑/轮力/高保真误差矩阵验收，不操作真车。

基线：当前原始 main（未改代码）macOS 执行 `JAVA_HOME=/Users/yuhao1118/.wpilib/2027_alpha7/jdk ./gradlew build` 已通过，25 s，普通测试/格式/JNI 桌面加载完成；日志 `/Users/yuhao1118/frc-workspace/frc-2027/.trae/drive-sim/baseline-build.log`。API 探针（`HAL.initialize` + `TunerConstants6766.TunerSwerveDrivetrain`）已通过，drive/CANcoder/Pigeon SimState 反馈 OK、100 ms 后 `odometryValid=true`；日志 `/Users/yuhao1118/frc-workspace/frc-2027/.trae/drive-sim/api-probe.log`。桌面力矩探针：原生 `SwerveModule` drive `TorqueCurrentFOC`、official `updateSimState` 每 5 ms 推进、`proLicensed=true`、`controlMode=VelocityTorqueCurrentFOC`、`moduleVelocity≈0.961 m/s`（目标 1 m/s）、`odometryValid=true`、`ControlTimesyncFreqHz=0`；日志 `/tmp/frc-drive-official-r2/native-torque-probe.log`。三者只证明原生入口/反馈 API 可加载、基线构建可用、当前 native 力矩/官方仿真入口可工作，不证明 r2 运动/闭环/FOC 控制通过或实车标定。

r2 验证结果见 [report.md](report.md)；r3 代码与构建/原生仿真验证已完成（BUILD SUCCESSFUL in 10s、82 tests 0 failures 0 errors 0 skipped、原生 FOC 跟踪/增益/视觉测试通过），GUI straight/arc/cancel 与新 REPLAY 本轮桌面工具停止未重跑，保留 r2 真实结果与截图归属 r2。下表"实际结果"列 r2 行属 r2，r3 行回填本次原生验证结果。

## 1. 代码检查

| 需求 | 场景或边界 | 命令/操作及前提 | 预期结果 | 实际结果 |
| --- | --- | --- | --- | --- |
| FR-001 | 同请求共用 | 代码检查：`DriveIOSim extends DriveIOPhoenix`，走同一 `ModuleRequest` | 无第二份请求逻辑；`withUpdatePeriod(0)`/`EnableFOC(true)` 一致；`proLicensed=true` | r2 通过；A/B `proLicensed=true`，r2 `kDriveClosedLoopOutput=TorqueCurrentFOC`，`MotorModels` FOC 参数。r3 通过：`kDriveClosedLoopOutput=Voltage`、A/B `proLicensed=true`、`EnableFOC(true)` 共用，`TunerConstants6766GainsTest` 六条通过 |
| FR-002 | 官方推进 | 代码检查：极薄 `SimSwerveDrivetrain` 封装 + 5 ms Notifier 推进唯一官方模型 | 无 `PhysicsWorld`/`SensorFaults` 残留；不双重推进；物理全部在官方 final `update()` | 通过；`simulation/PhysicsWorld.java`、`SensorFaults.java` 已删除；`DriveSimModel extends SimSwerveDrivetrain` 只调 `update()` + `transformBy(twist.exp())` 记录位姿 |
| FR-003 | drive Voltage+FOC | 代码检查：`TunerConstants6766` drive `kDriveClosedLoopOutput=Voltage`，drive gains 基线转子单位 | steer 保持 `Voltage`；B 不变；`MotorModels` 选 FOC 参数 + KrakenX44 | r2 行为属 r2；r3 通过：drive/steer 均 `Voltage`+FOC，drive gains kP=0.15965973333333333/kS=0.2568625/kV=0.12205576154074074/kA=0.008675472213333334，`TunerConstants6766GainsTest` 验证四轮 Voltage 输出+完整基线增益+steer 增益+5.12 极速+A/B proLicensed |
| FR-004 | 视觉适配 | 代码检查：`VisionSimProducer` 用 `VisionSystemSim.update(pose)` + 当前模型位姿 | 无 `PhysicsWorld` 依赖；无重复历史缓冲；`FrameObservation` 契约不变 | 通过；`VisionSimProducer` 仅 `system.update(modelPose.get())`；`VisionAssembly` 用 `sim::modelPose` |
| FR-007 | timesync 边界 | 代码检查：控制 timesync 未启用（`ControlTimesyncFreqHz=0`）、无伪造 enabled | DAQ 采样同步适用条件/时间戳确认；控制 timesync 列为唯一待确认项 | 通过；native 探针 `ControlTimesyncFreqHz=0`；`ModuleRequest` 无 `UseTimesync` 入口；列为唯一保留项 |

## 2. 标准构建与 SIM 场景

DS 使能前提：按 [工作区搭建](../../docs/guidance/workspace-setup.md) 4.1 节加载 `HALSIM_EXTENSIONS` 对应平台的官方 `ds_socket` 扩展后再启动 `./gradlew run`；裸 `./gradlew run` 只启动 SIM，不默认已能接 DS 输入。

| 需求 | 场景或边界 | 命令/操作及前提 | 预期结果 | 实际结果 |
| --- | --- | --- | --- | --- |
| FR-006 | 标准构建 | `JAVA_HOME=/Users/yuhao1118/.wpilib/2027_alpha7/jdk ./gradlew spotlessApply build` | 编译、格式、普通测试通过；JNI 桌面加载 | r2：BUILD SUCCESSFUL，82 tests PASSED；`/tmp/frc-drive-implementation/build-r2-verified.log`。r3：BUILD SUCCESSFUL in 10s，JUnit XML 82 tests、0 failures、0 errors、0 skipped（本次 compileJava/compileTestJava/test 均执行）；`/Users/yuhao1118/frc-workspace/frc-2027/.trae/glm-drive-review/build-r3.log` |
| FR-006 | straight | `./gradlew run -Dfrc.sim.pose=2,2,0`，DS 选 straight 使能 | `Auto/Result=SUCCESS`；到点满足容差 | r2：SUCCESS；fused 0.000824519 m / 0.00195648°；`akit_26-12-07_12-29-42.wpilog`。r3：未重跑 |
| FR-006 | arc | 同上选 arc | `Auto/Result=SUCCESS`；到点满足容差 | r2：SUCCESS；fused 0.012998597 m / 0.50640695°；`akit_26-12-07_12-40-47.wpilog`。r3：未重跑 |
| FR-006 | 禁用停车 | straight/arc 运行中 DS 禁用 | `Drive/Request=Idle`；`TrueVelocity` 衰减至停；`Result=CANCELLED` | r2：取消场景验证：`Drive/Request=Idle`，模型速度由 0.475 m/s、0.491 rad/s 在 0.350313 s 后降至 0.01 以下，`Auto/Result=CANCELLED`；`akit_26-12-07_12-45-08.wpilog`。r3：未重跑 |
| FR-006 | 取消重运行 | 自动刚开始未离起点时禁用，再选同路线使能 | `Scheduler/Events` 含 INITIALIZE/INTERRUPT/FINISH；新 `Auto/Phase`；最终 `SUCCESS` | r2：通过；Scheduler 含 INITIALIZE(2683187.562)/INTERRUPT(2683187.902)/INITIALIZE(2683252.059)/FINISH(2683255.329)；重跑 SUCCESS，fused 0.013548749 m / 0.23033929°。r3：未重跑 |
| FR-003 | Voltage 速度跟踪 | straight 运行中观察 `RealOutputs/Drive/*` 速度跟踪 | 速度跟踪稳定；drive 增益为基线转子单位实际值 | r2 行为属 r2（`TorqueCurrentFOC`）；r3 原生测试通过：`DriveIOSimTest` 两条原生集成通过，Pro=true、闭环输出 Voltage、实际 ControlMode=VelocityVoltageFOC，1 m/s 四轮目标 0.8–1.2 m/s 跟踪断言通过。r3 GUI straight 未重跑 |

到点标准沿用 `TrajectoryConstants` 现有容差（位置 0.03 m、朝向 1.5°、速度 0.10 m/s、角速度 0.12 rad/s、稳定 0.10 s）。每个场景记录 `Simulation/GroundTruth`（官方模型位姿）与 `Localization/FusedPose` 各自对 `Auto/TargetPose` 的误差。

已知限制：偏离起点后直接重跑不保证成功。较晚取消（已走到约 (2.37, 2.08, 0.29)）后直接重跑返回 TIMEOUT（`akit_26-12-07_12-42-30.wpilog` / `cancel-restart-live.json`），未改自动策略；标准场景限定起点附近取消重跑已通过。

## 3. 批次与假时钟测试调整

| 需求 | 场景或边界 | 命令/操作及前提 | 预期结果 | 实际结果 |
| --- | --- | --- | --- | --- |
| FR-006 | 假时钟测试生命周期 | 修改依赖 `PhysicsWorld` 的测试：删除直接测 PhysicsWorld 内部的用例；Phoenix 集成测试用实际原生时间与关闭生命周期 | 原生 SimState 异步时间戳不被假时钟覆盖；关闭生命周期正确释放 | 通过；`DriveIOSimTest` 用实际原生时间与 `close()` 生命周期；旧 `PhysicsWorldTest` 已删除 |
| FR-006 | 批次频率 | 250 Hz 是目标 DAQ 设置，不能断言每 10 ms 必有固定 3 个原生样本 | sample-major 形状、有效样本时间递增、窗口内实测频率符合；`rawValid`/`valid` 分别反映原生与有效状态；`resetPose` 不移动模型参考位姿断言保留 | straight 全源 0 形状错误、244.3486 Hz、有效率 1；arc/cancel 停进程时最后 timestamp 有 1–2 个数组形状差异（SDK 单独统计排除后 0 错误、233.133/241.477 Hz）；`resetPose` 不移动模型断言通过 |

## 4. 相机 NT 与 REPLAY

| 需求 | 场景或边界 | 命令/操作及前提 | 预期结果 | 实际结果 |
| --- | --- | --- | --- | --- |
| FR-004 | 相机 NT 发布 | SIM 启动后观察 NT/AdvantageScope | `sim-6766-A-<相机>-processed` 流默认开；`VisionSystemSim-main/Sim Field` 显示模型位姿、相机、可见目标；三维识别线 `RealOutputs/Vision/<相机>/TagPoses` | r2：三相机 Connected=true；三台 raw/processed CameraPublisher 入口 connected=true、streams URL 已发布；32 tags 刷新；`arc-nt-final.json`。r3：`PhotonPhysicsSimTest`/`VisionSimTest` 原生通过（三相机 NT 帧、场地图、NT 入口，非视频流播放验收）；GUI 观察未重跑 |
| FR-004 | 三相机与场地图 | SIM 启动后观察 Field2d | 三台相机均接入；apriltag 刷新正常 | 三相机帧 8845/8845/8846；`VisionSystemSim-main/Sim Field` 含 Robot/cameras/apriltag/visibleTargetPoses；官方 `cameras` 字段只列本轮已曝光相机，截图 1–2 台而非固定 3 台（源码可证，非装配遗漏） |
| FR-005 | REPLAY 原始输入复现 | 先停 SIM 进程（Ctrl+C），再 `AKIT_LOG_PATH=<源日志> ./gradlew run` | 控制重算；REPLAY 不创建设备；`ReplayOutputs` 与 `RealOutputs` 同名字段对应 | r2：两次 REPLAY 通过：straight FusedPose 7288/0、AutoResult 1/0；cancel+success FusedPose 10899/0、AutoResult 2/0、DriveRequest 7/0；重放完整周期形状 0 错误。r3：本轮桌面工具停止未重跑 |

## 5. AdvantageScope 截图

截图在验收阶段采集，使用 AdvantageScope 原生软件真实画面，非生成示意图。

| 需求 | 场景 | 截图内容 | 实际结果 |
| --- | --- | --- | --- |
| FR-002 | straight 完成 | `Simulation/GroundTruth` 与 `Localization/FusedPose` 轨迹 | `straight-field-native.jpg`：同源日志 RealOutputs 模型/融合/目标终点值重合 |
| FR-005 | REPLAY 对比 | 源日志与回放同名字段 | `replay-position-and-result.jpg`：两份 x 位姿曲线重叠（3.999181 m）、两份 SUCCESS 与 Idle |
| FR-004 | 相机与场地图 | `VisionSystemSim-main/Sim Field` + 三相机识别线 | `vision-field-native.jpg`：官方实时模型/三相机 TagPoses 绑定及真实识别线；`vision-cameras-and-tags.jpg`：官方 camera 曝光位姿与 32 tags 真实场地图 |

## 未验证项

- 实车 CAN、固件、精度：不在本次范围，需用户单独授权。
- A drive `Voltage`+FOC 实车标定：SIM 桌面观察速度跟踪，实车增益标定待实车验收。
- 控制 timesync 效果：缺 native 请求入口与 SystemCore 明确支持证据（见 research §4），本轮不启用、不伪造 enabled，列为唯一待确认项，无效果可验。
- 打滑/轮力/高保真误差矩阵：官方 sim 模型假设无打滑，本轮不做。
- CombatB 配置：仍是未标定示例，不扩大验收。
- Linux/Windows 桌面：本轮仅在 macOS 验证。
- 视频流播放：NT 入口发布通过，但桌面 1181–1186 端口占用，视频流播放未验证。

## 真实硬件操作

本次不涉及。实车部署、固件操作需用户明确授权，另行验收。
