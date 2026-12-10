# 日志契约

核心输入每周期完整记录。显示降频可以减少仪表盘负担，不能裁掉高频批次、相机帧或身份字段。

| 路径 | 数据/单位 | 用途 |
| --- | --- | --- |
| `/RealMetadata/RobotMode`、DriveCalibrationVersion | 运行模式 / 标定版本 | 诊断当前身份，不用于回放重建；回放日志保留并新增 `/ReplayMetadata/` |
| `/Driver` | 摇杆、按钮、连接 | 重算控制所需手柄输入；联盟不在 IO 边界记录，由框架 `DriverStation/AllianceStation` 记录与回放 |
| `/Drive/State` | 轮组、原始陀螺仪、采样数组、DAQ、电压/电流、5 Hz 温度/CAN 利用率和错误计数 | 不再依赖 Phoenix 已融合位姿重建定位；SIM 的 CAN 状态为 Unavailable |
| `/Vision/Frames` | 结构化 `FrameObservation` 数组及相机状态（@AutoLog，不经 Gson） | 曝光/发布/同步、标签数、距离、歧义、求解策略（含 `CONSTRAINED`）、独立航向、位姿；TagIds 与 TagCameraIndices 保存最新检测快照和逐项对应的相机来源。`FrameObservation` 实际 109 字节，`solve` 为 int32 枚举 |
| `/RealOutputs/Vision/<逻辑名>/Connected` | `Boolean`，逐相机逐周期 | 真实连接状态；Published ≠ Connected ≠ Accepted。Boolean 属于 Discrete Fields，dashboard 用 stripes 展示 |
| `/RealOutputs/Vision/<逻辑名>/TagPoses` | `Pose3d[]`，检测标签在场地布局中的完整位置和朝向 | 逐相机三维识别线；不依赖定位接受，每周期发布，空数组清除旧线 |
| `VisionSystemSim-main/Sim Field` | 仅 SIM：PhotonVision 标准 Field2d（经 Telemetry.log） | 机器人真值、本轮曝光相机位姿、apriltag、二维可见目标；估计显示使用 Drive/FusedPose |
| CameraServer `sim-<代号>-<相机>-raw` / `-processed` | 仅 SIM：PhotonCameraSim 视频流（默认开） | 模拟相机画面；processed 流叠加标签检测角点/包围框，用 AdvantageScope Camera Streams 查看 |
| `/RealOutputs/Drive/*` | 位姿估计：FusedPose、OdometryOnly、Quality、预测、`Vision/<相机>/Decision`；控制：请求/执行速度、模块目标、ForceX/Y、Request | 位姿估计由底盘提供，相机融合决定在 Drive/Vision/<camera>/Decision；generator 约束与设备执行 |
| `/RealOutputs/Auto/*`、`Assist/*` | 目标、沿/横轨误差、航向、反馈、结果 | 生命周期、连续段、收敛、失败原因 |
| `/RealOutputs/Scheduler/Events` | 每周期 JSON 事件数组 | 名称、requirements、初始化/结束/中断者；固定键保留同周期多个事件。对象的键顺序随 JVM 变化，回放比较时按内容解析 |
| `/RealOutputs/Lights/Regions/*` | 来源、效果、进度、像素 | 分区仲裁与覆盖依据 |
| `/RealOutputs/Robot/Components` | `Pose3d[]`，恰好 9 项纯 robot-relative 组件位姿（model_0..8：固定架/一级/二级/arm 支架/intake 支架/arm 近+远轮组/intake 滚筒+居中滚筒；三 roller 角度输入中 arm roller 驱动两组真实黑轮，非四组自制 marker） | AdvantageScope 3D 机身+电梯伸缩+arm/intake/三 roller；base 单独绑 `Drive/FusedPose` 作父变换，不进数组、不输出重复字段；REPLAY 同路径重算 |
| `/Elevator/Inputs`、`/Arm/Inputs`、`/Intake/Inputs` | 位置/速度/电压/电流/linebreak/连接（@AutoLog，仅设备反馈） | 三机构 IO 边界反馈；控制模式/请求不在 Inputs，由机构类 recordOutput |
| `/RealOutputs/Elevator/*` | Goal/Position/Velocity/Volts/AtGoal | 上层流程写入的位置目标、设备反馈与到位判据；另有 `Simulation/Elevator/Position`、`Simulation/Elevator/Velocity` 真值；REPLAY 重算 |
| `/RealOutputs/Arm/*` | PivotRequested/PivotEffectiveRad/RollerRequested/PositionRad/VelocityRadS/Volts/PivotControlMode/PivotPositionRequest/RollerControlMode/RollerDutyRequest/HasObject/Connected | arm pivot+roller 双 debouncer hasObject；REPLAY 重算 |
| `/RealOutputs/Intake/*` | PivotRequested/PivotEffectiveRad/RollerRequested/PositionRad/VelocityRadS/Volts/RollerVolts/CenteringVolts/PivotControlMode/PivotPositionRequest/RollerVoltsRequest/CenteringVoltsRequest/HasCoral/Connected | intake pivot+roller/centering+linebreak hasCoral；REPLAY 重算 |
| `/RealOutputs/Superstructure/*` | SystemState/Mode/Side/CoralLevel/AlgaePickupHeight/AlgaeScoreTarget/HeldPiece/HasObject/HasCoral/FaultLatched/FaultReason/ActiveHoldKey/ArmObservationValid/IntakeObservationValid/ActualArmRoller/ActualIntakeRoller/StageTarget(Elevator/Arm/Intake)/MaterialFeedSinceSec/ClearSinceSec/ActionCompleted/Reef(SideCloserToReef/AtSafeReefDistance/AtSafePlacementDistance/LocalizationValid/AllianceKnown/LockedReefSide/ManualSideOverride/ReefClampActive/StartupIdle/WaitingReason) | 上层根图的状态、选择、物料归属、reef 感知决策与故障输出；HasObject/HasCoral/HeldPiece 是 computed outputs 非 IO Inputs；ReefClampActive 标识净空钳制范围（仅 Coral L2–L4 得分链及安全回收），StartupIdle 标识首次使能待机 arm 保持 UP |
| `/RealOutputs/GamePieces/<key>` | `Pose3d[]`，field-relative 道具位姿 | 当前键为 `Coral` 和 `Algae`，来源见 `coordinates-config.md` 的道具可视化坐标；无道具时发空数组。AdvantageScope 在 Poses 区域拖入字段后，点字段左侧 Edit field configuration 按钮，类型选 Game Piece，再在同一菜单顶部选 Variant 名称（如 2025 field 选 Coral/Algae、2026 field 选 Fuel）；同 key 多来源拼接，多 key 分开；已注册 key 全空时逐周期发空数组清残影；无 source 不输出；REPLAY 同路径从恢复输入重算 |

回放走 AdvantageKit 原生 REPLAY 模式，输出在 `/ReplayOutputs/`；AdvantageKit WPILOGReader 会跳过旧 ReplayOutputs。日志用 AdvantageScope 查看。

日志不保存或恢复模块配置 JSON，不维护参数或轨迹哈希。标定版本是诊断元数据；重算使用当前代码和配置，设备输入仍以 `Logger.processInputs` 恢复的数据为准。

TagIds 与 TagCameraIndices 是新日志的必需输入，数组等长、索引指向 Cameras。单相机最新帧替换快照，无新帧保持，空帧或断连清空。REPLAY 按相同输入重建 TagPoses，不读取相机、仿真地图或旧格式补值。

没有独立 GroundTruth 的实车日志没有可用的真值误差样本。定位尚未初始化时的误差不能混入标称路径精度验收。

## NT / 源日志 / 回放路径对应

AdvantageKit 在 NT 实时发布时带 `/AdvantageKit/` 前缀，写盘 `.wpilog` 时去掉该前缀；回放输出在 `/ReplayOutputs/`。观测时按下表在 NT 与日志间对应同一字段：

| 来源 | 字段路径（以 `Drive/FusedPose` 为例） |
| --- | --- |
| NT 实时 | `/AdvantageKit/RealOutputs/Drive/FusedPose` |
| 源日志 `.wpilog` | `/RealOutputs/Drive/FusedPose` |
| 回放日志 `.wpilog` | `/ReplayOutputs/Drive/FusedPose` |

`/RealMetadata/*`（RobotMode、DriveCalibrationVersion 等）记录源日志的身份与标定版本，回放日志保留这些键并新增 `/ReplayMetadata/*`（`RobotMode=REPLAY` 等）。均用于诊断当前身份和实车日志匹配，不参与回放重建。

REPLAY 由 `WPILOGReader` 读源日志原始输入、`Logger.processInputs` 恢复，控制重算后写 `_replayed` 日志；AdvantageKit 会跳过旧 ReplayOutputs。

## 排障字段映射

按问题查对应字段，区分输入、定位、控制与设备执行：

| 现象 | 先看字段 |
| --- | --- |
| 定位不足 / 里程计漂移 | `Drive/Quality`、`Drive/OdometryOnly` |
| 视觉融合是否接受 | `Vision/<相机>/Decision`、`Vision/Frames` |
| 物理真值（仅 SIM） | `Simulation/GroundTruth`、`Simulation/TrueVelocity`（官方模型位姿） |
| 控制到点 vs 真值误差 | `Auto/TargetPose`、`Drive/FusedPose`、`Simulation/GroundTruth` |
| 自动生命周期与中断 | `Scheduler/Events`、`Scheduler/Command`、`Scheduler/Event`、`Scheduler/Interruptor` |
| 自动结果与阶段 | `Auto/Result`、`Auto/Phase`、`Auto/Name` |
| 设备执行与请求 | `Drive/Request`、`Drive/State`、`RealOutputs/Drive/*` |
| 实车日志匹配运行 | `RealMetadata/RobotMode`、`RealMetadata/DriveCalibrationVersion`、`Auto/Name`、`Scheduler/Events` |

实车日志匹配运行的字段（RobotMode、Auto/Name、Scheduler/Events）已由本表覆盖。版本对应优先核对日志已有元数据与部署记录；当前 Robot.java 无 GitSHA/精确部署 commit，是明确缺口，不将当前 HEAD 当那次实测版本。
