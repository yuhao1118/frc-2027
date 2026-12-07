# 实施计划

## 1. 技术设计

### 1.1 职责与边界

物理全部交给官方 `SimSwerveDrivetrain`；本工程只做官方推进调用、位姿快照和视觉适配。

| 类 | 职责 | 不做什么 |
| --- | --- | --- |
| `DriveIOPhoenix`（共用后端） | 持有 native drivetrain；订阅信号；DAQ 回调复制入队；`ModuleRequest` 下发四轮状态+轮力；读取反馈批次和诊断 | 不做物理积分；不创建 sim-only 配置 |
| `DriveIOSim extends DriveIOPhoenix` | 复用父类设备/请求/反馈；持有极薄 `SimSwerveDrivetrain` 封装与 5 ms Notifier；主周期只读缓存 | 不写电机/轮力/接触/打滑动力学；不调用 `drivetrain.updateSimState` 双重推进；不新建后台控制决策线程 |
| `DriveAssembly` | 按模式选 IO；SIM 初始场地摆放由极薄封装设置模型初值 | 不用 `drivetrain.resetPose` 冒充物理摆放；REPLAY 仍空 IO |
| `VisionSimProducer`/`VisionIOPhotonVisionSim` | 向官方 `VisionSystemSim.update` 提供当前模型位姿；三相机/Field2d/NT 不变 | 不自建 capture/deliver/历史缓冲；不注入故障；不读 `SwerveDriveState.Pose` 或 `FusedPose` 生成观测 |

继承方案与 2910 的 `SwerveIOSim extends SwerveIOCTRE` 同思路；1678 的 5 ms Notifier + `updateSimState` 推进路径在本任务直接采用。

### 1.2 主流程步骤表（SIM）

5 ms Notifier 在后台按原生时间实际 dt 推进唯一官方模型并发布只读位姿快照；主周期只读缓存并记录/定位/调度，不与主周期重复推进。后台只运行厂商仿真与快照，不运行机器人控制决策。

| 步骤 | 角色 | 输入 | 动作 | 结果 | 失败边界 |
| --- | --- | --- | --- | --- | --- |
| 0. 装配 | `DriveAssembly` | 运行模式 | SIM 选 `DriveIOSim`；极薄封装设置模型初始位姿 | native 设备就绪 | 设备创建失败→报告 |
| 1. 后台推进（SIM 独有） | 5 ms Notifier | 原生 dt | 推进官方 `SimSwerveDrivetrain.update()`；battery 取 `RobotController.getBatteryVoltage()`；发布只读位姿快照 | 官方模型更新 SimState；位姿缓存刷新 | dt≤0→跳过推进 |
| 2. 主周期读取 | `DriveIOPhoenix.updateInputs` | native `getStateCopy` + DAQ 批次 | `super.updateInputs` 读 native 状态/反馈（主周期只读缓存） | `DriveIOInputs` sample-major 批次填充 | `rawValid`/`valid` 分别反映原生与有效状态 |
| 3. 定位 | `Drive.updateLocalization` | 反馈批次 | 估计器更新 | 位姿估计 | 批次无效→不更新 |
| 4. 调度 | 命令→`Drive.runVelocity` | 驾驶/自动请求 | Drive 限速 → PathPlanner generator 离散化 | 四轮状态 + 最终轮力 FF | — |
| 5. 共用请求 | `DriveIOPhoenix.setModuleTargets` | 四轮状态 + 轮力 | 同一 `ModuleRequest`（`Velocity`/`Position` + 轮力 FF + `withUpdatePeriod(0)` + `EnableFOC(true)`）下发 native module | native 控制器算电压/电流 | 请求失败→诊断位记录 |
| 6. 关闭 | `DriveIOSim`/`DriveIOPhoenix` | 生命周期结束 | 先停止/关闭 sim Notifier；再 `close` native IO（`drivetrain.close()` 销毁 native DAQ 线程） | 资源释放 | REPLAY 空 IO 不建设备 |

线程归属：步骤 1 在 5 ms Notifier 后台线程（仅厂商仿真+快照，不运行控制决策）；步骤 2–5 在主线程。DAQ 回调仍只复制入队。共享可变控制请求只归输出线程（`DriveIOPhoenix` 拥有 `ModuleRequest` 实例），不在后台决策。native DAQ 线程构造后已启动，`close` 负责销毁。

### 1.3 模型位姿快照

极薄 `SimSwerveDrivetrain` 封装/子类仅从官方模型输出（`m_modules`/`m_kinem`/`m_lastAngle` 已核实 `protected` 可读）用 WPILib 几何转换记录当前位姿，发布到只读缓存，供相机/场地图使用。不读 `SwerveDriveState.Pose`（native 估计器产物，受 `resetPose`/`addVisionMeasurement`/传感器配置影响）或 `Localization/FusedPose` 作为视觉源。不维护仅为相机服务的 2 s 历史缓冲——官方 `VisionSystemSim` 自带 1.5 s poseBuffer 与曝光历史计算（源码已核实 `/tmp/frc-drive-official-r2/vendor-sources/org/photonvision/simulation/VisionSystemSim.java:385–441`）。初始场地摆放由封装设置模型初值，`Localization.resetPose`/native `resetPose` 不移动模型参考位姿。

### 1.4 视觉适配

删除 `PhysicsWorld` 后，`VisionSimProducer` 简化为官方 `VisionSystemSim` 对象适配或合入 `VisionIOPhotonVisionSim`：

- 向 `VisionSystemSim.update(pose)` 提供当前模型位姿（来自 §1.3 快照缓存）；官方自带 1.5 s poseBuffer + `PhotonCameraSim.consumeNextEntryTime`/latency 曝光历史（源码已核实 `/tmp/frc-drive-official-r2/vendor-sources/org/photonvision/simulation/VisionSystemSim.java:385–441`）。
- 删除自建 capture/deliver 管线、`pose()`/`time()`/`samplePose()` 历史方法和 `SensorFaults` 故障注入；延迟用固定配置值。
- 标准 `Field2d`（`VisionSystemSim-main/Sim Field`）和三相机/NT 发布不变。
- 读取端 `VisionIOPhotonVision` + 共用 `Solver` 和 `FrameObservation` 契约不变。

`VisionAssembly` 的 `driveIO instanceof DriveIOSim` 判断改为查询位姿快照接口，不反向依赖 `PhysicsWorld`。

### 1.5 Pro 与 Voltage+FOC

| 维度 | A 当前 | B 当前 | 本次处理 |
| --- | --- | --- | --- |
| `proLicensed` | false | false | A/B 均改 true（用户要求） |
| drive 输出 | Voltage | Voltage | drive 与 steer 均保持 Voltage+FOC（r3 不采用 TorqueCurrentFOC） |
| steer 输出 | Voltage | Voltage | 保持 Voltage+FOC |
| drive 增益 | 电压单位（V） | 电压单位 | r3 恢复基线转子单位实际值（kP=0.15965973333333333/kS=0.2568625/kV=0.12205576154074074/kA=0.008675472213333334） |
| `commissioned` | true | false | A 保持；B 仍是未标定示例 |
| 电机型号 | KrakenX60 | Falcon500 | 保持各自；MotorModels 选 FOC 数学参数，新增 KrakenX44 分支 |

drive 与 steer 均用 `Voltage` 输出 + `withEnableFOC(config.drive().proLicensed())`；有 Pro 许可时设备在 Voltage+FOC 下运行。TorqueCurrentFOC 实施难度大、收益不高，本项目不采用。增益单位为 Voltage（V）：kP=V/(rps)、kS=V、kV=V/(rps)、kA=V/(rps²)，作用在转子侧，gear ratio 由 native `SwerveModule` 处理。轮力 FF 仍只由 generator 提供一次。

### 1.6 timesync 边界

控制 timesync 与 DAQ 采样同步是两件事，详细证据见 [调研](research.md) §4。本轮：确认原生 DAQ 采样同步（26.70 跨总线 `waitForAll`/`refreshAll`）适用条件/时间戳，不称为控制请求同步；控制 timesync 缺 native 请求入口（`ModuleRequest` 不暴露 `UseTimesync`，`apply(ControlRequest, ControlRequest)` 仅 characterization）与 SystemCore 明确支持证据，列为唯一待确认项，不设默认 true 开关、不伪造 enabled。

### 1.7 删除文件与受影响调用方

| 删除文件 | 原用途 | 受影响调用方 | 适配方式 |
| --- | --- | --- | --- |
| `simulation/PhysicsWorld.java` | 自建刚体/接触/打滑/电池/真值历史 | `DriveIOSim`、`VisionSimProducer`、`VisionAssembly`、`DriveAssembly` | `DriveIOSim extends DriveIOPhoenix` + 极薄封装 + 5 ms Notifier；视觉改用当前模型位姿 |
| `simulation/SensorFaults.java` | 传感器故障注入参数 | `PhysicsWorld`、`VisionSimProducer` | 删除故障注入；视觉延迟用固定配置值 |
| `simulation/` 下相关物理测试 | 直接测 PhysicsWorld 内部 | `PhysicsWorldTest` 等 | 删除或改为通过官方 SIM 测 |

`MotorModels` 保留（`Drive` 的 PathPlanner `RobotConfig` 仍需要），改为按 Pro 选 FOC 数学参数，新增 KrakenX44 分支。`DriveConfig` 的 mass/inertia/friction/slipCurrent/maxSteerRate 保留（PathPlanner generator 仍需要）。

### 1.8 风险与实施顺序

1. `DriveConfig` A/B `proLicensed=true`；`TunerConstants6766` drive 输出保持 `Voltage`+FOC，drive gains 恢复基线转子单位实际值；`MotorModels` 选 FOC 参数，新增 KrakenX44 分支。
2. 极薄 `SimSwerveDrivetrain` 封装 + 5 ms Notifier 推进；`DriveIOSim extends DriveIOPhoenix` 只读缓存；删除 `PhysicsWorld`/`SensorFaults`。
3. `VisionSimProducer`/`VisionIOPhotonVisionSim`/`VisionAssembly` 适配当前模型位姿，删除故障注入与历史复刻。
4. 调整依赖 `PhysicsWorld` 的测试；跑标准场景。

风险：r3 恢复基线增益后需 SIM 桌面确认速度跟踪不回归；实车标定待实车验收。

## 2. 改动对应

| 需求 | 涉及文件或行为 | 实施方式 | 验证 |
| --- | --- | --- | --- |
| FR-001 | `DriveIOSim extends DriveIOPhoenix` | 复用 `ModuleRequest`/信号订阅/DAQ；`proLicensed=true`、`EnableFOC(true)` | test-plan 代码检查 + 集成 |
| FR-002 | 极薄 `SimSwerveDrivetrain` 封装 + 5 ms Notifier；删除 `PhysicsWorld` | 官方 final update 推进 + 只读位姿快照 | test-plan 桌面 SIM |
| FR-003 | `TunerConstants6766` drive `Voltage`+FOC + 基线转子增益；`MotorModels` FOC + KrakenX44 | drive gains 恢复基线实际值；steer `Voltage` | test-plan 代码检查 + 桌面 SIM |
| FR-004 | `VisionSimProducer`/`VisionIOPhotonVisionSim`/`VisionAssembly` 适配 | 官方 `VisionSystemSim.update` + 当前模型位姿；删除历史复刻 | test-plan 相机 NT |
| FR-005 | REPLAY 路径不变 | `DriveAssembly` REPLAY 仍空 IO | test-plan 回放 |
| FR-006 | 标准场景不回归 | straight/arc/禁用/取消 | test-plan 标准场景 |
| FR-007 | timesync 边界 | 确认 DAQ 采样同步适用条件/时间戳；控制 timesync 列为唯一待确认项 | test-plan 代码检查 |
| FR-001~004,007 | 同一任务同步根 `AGENTS`/`README`/`ARCHITECTURE`、drive/vision/localization AGENTS、`guidance/ctre-integration`/`development`、`coordinates-config`/`logging`/`verification-scenarios`；若保留 `Simulation/GroundTruth`/`TrueVelocity` 键说明来自官方理想模型参考（非实车精度证明），若改键同步 `dashboards/advantagescope/{auto,drive,vision}.json`、README 与 `workspace-setup` 示例 | 同一任务更新入口文件（不另开任务） | 文档检查 |
