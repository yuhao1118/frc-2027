# 日志契约

核心输入每周期完整记录。显示降频可以减少仪表盘负担，不能裁掉高频批次、相机帧或身份字段。

| 路径 | 数据/单位 | 用途 |
| --- | --- | --- |
| `/RealMetadata/RobotMode`、DriveCalibrationVersion | 运行模式 / 标定版本 | 诊断当前身份，不用于回放重建；回放日志保留并新增 `/ReplayMetadata/` |
| `/DriverStation/*` | DSAttached、AllianceStation、RobotMode、OpMode、Enabled | 驾驶站附着、站位、模式、具体选项和使能。与元数据的 SIM / 实车身份分开 |
| `/Driver` | 摇杆、按钮、连接，含 `LateralAlign` | 旧日志缺少侧向键时默认 false。联盟不在 IO 边界记录，由框架 `DriverStation/AllianceStation` 记录与回放 |
| `/Power/Inputs` | Version、Present、Connected、VoltageVolts、ControllerVolts、TotalCurrentAmps | Version=1 采用逐台供电电流。PDH 总电流只作对照，掉线时改用主控电压。旧版只有电压时按电压与动作推演，整表缺失时只看动作，两者均标 MissingInputs |
| `/Drive/State`、`/Elevator/Inputs` | SupplyCurrentAmps、SupplyAgeSeconds、SupplyValid、SupplyStatus | 带符号原值。前四行走、后四转向，组内 FL/FR/BL/BR，电梯主、从。原 DriveCurrentAmps、SteerCurrentAmps、StatorCurrentAmps、FollowerStatorCurrentAmps 仍为定子电流 |
| 同上 | LimitTargetAmps、LimitConfirmedAmps、LimitGeneration、LimitDurationMs、LimitStatus | 下一次输入采样记录单机目标、最后确认、目标代次、上次调用耗时和结果。NaN 未知，正无穷表示原上限未启用。`BASELINE` 表示启动读回成功，`BASELINE_<CTRE 返回名>` 表示最终读失败，`OK` 表示厂商写入成功。同一目标重试不增加代次，耗时只表示上一次调用，不能由代次推算尝试次数。回放只恢复诊断 |
| `/RealOutputs/RobotState/Power/*` | Intent、Profile、Reason、VoltageVolts、SupplyCurrentAmps、ValidMotors、MotorCount、MissingInputs | 动作 NORMAL / ELEVATOR_UP，保护 CONSERVE / CRITICAL 优先。合计仅含有效正向取电，缺测时只报部分和。回放比较 `/ReplayOutputs/` 下同名字段 |
| `/RealOutputs/Drive/Power/*`、`/RealOutputs/Elevator/Power/*` | DriveAmps、SteerAmps、SupplyAmps 和 DriveCapAmps、SteerCapAmps、CapAmps | 分组取电合计与本周期各台候选上限。Cap 为 0 表示恢复原配置。实际确认看各台 LimitConfirmedAmps |
| `/Drive/State` | 轮组、原始陀螺仪、采样数组、DAQ、电压/电流、5 Hz 温度/CAN 利用率和错误计数 | 不再依赖 Phoenix 已融合位姿重建定位；SIM 的 CAN 状态为 Unavailable |
| `/Vision/Frames` | 结构化 `FrameObservation` 数组及相机状态（@AutoLog，不经 Gson） | 曝光/发布/同步、标签数、距离、歧义、求解策略（含 `CONSTRAINED`）、独立航向、位姿；TagIds 与 TagCameraIndices 保存最新检测快照和逐项对应的相机来源。`FrameObservation` 实际 109 字节，`solve` 为 int32 枚举 |
| `/RealOutputs/Vision/<逻辑名>/Connected` | `Boolean`，逐相机逐周期 | 真实连接状态；Published ≠ Connected ≠ Accepted。Boolean 属于 Discrete Fields，dashboard 用 stripes 展示 |
| `/RealOutputs/Vision/<逻辑名>/TagPoses` | `Pose3d[]`，检测标签在场地布局中的完整位置和朝向 | 逐相机三维识别线；不依赖定位接受，每周期发布，空数组清除旧线 |
| `VisionSystemSim-main/Sim Field` | 仅 SIM：PhotonVision 标准 Field2d（经 Telemetry.log） | 机器人真值、本轮曝光相机位姿、apriltag、二维可见目标；估计显示使用 RobotState/Pose/FusedPose |
| CameraServer `sim-<代号>-<相机>-raw` / `-processed` | 仅 SIM：PhotonCameraSim 视频流（默认开） | 模拟相机画面；processed 流叠加标签检测角点/包围框，用 AdvantageScope Camera Streams 查看 |
| `/RealOutputs/Drive/*` | 融合过程诊断：FusionParameters、RejectedSamples、AcceptedVision、`Vision/<相机>/Decision`、PoseReset；控制：请求/执行速度、模块目标、ForceX/Y、Request | 融合由底盘完成，相机融合决定在 Drive/Vision/<camera>/Decision；generator 约束与设备执行 |
| `/RealOutputs/RobotState/Pose/*` | 位姿状态：FusedPose、OdometryOnly、Quality、Healthy，每周期一条；预测：PredictedPose、PredictionHorizonSeconds、PredictionInputAgeSeconds | `PoseState` 收到 `Drive` 发布的快照时记录状态；预测字段只在调用 `PoseState.predict` 时输出，目前没有生产调用方 |
| `/RealOutputs/Auto/*`、`Assist/*` | 目标、沿/横轨误差、航向、反馈、结果 | 生命周期、连续段、收敛、失败原因 |
| `/RealOutputs/Assist/Stage`、`TargetPose`、`FinalPose` | APPROACH 或 FINAL 时 TargetPose 是当前控制点，FinalPose 是冻结的终点。LATERAL 使用 TargetPose 定义目标轴 | 只在对应阶段和命令运行中解读，未知联盟为 INACTIVE |
| `/RealOutputs/Assist/OnLine`、`LateralErrorMeters`、`AtGoal`、`Result` | OnLine 允许纵向运动。AtGoal 要求最终点稳定 | 侧向或完整对位分别看本模式的标志。接管为 MANUAL_OVERRIDE，取消为 CANCELLED，定位异常为 FAULT，超时为 TIMEOUT，联盟未知为 UNKNOWN_ALLIANCE |
| `/RealOutputs/Scheduler/Events` | 每周期 JSON 事件数组 | 名称、requirements、初始化/结束/中断者；固定键保留同周期多个事件 |
| `/RealOutputs/Lights/Regions/*` | 来源、效果、进度、像素 | 分区仲裁与覆盖依据 |
| `/RealOutputs/Superstructure/*` | `State`（`IDLE`、`MOVE_UPPER`、`MOVE_LOWER`、`FAULT_LATCHED`） | 上层流程当前状态 |
| `/RealOutputs/RobotState/Health/Issues` | `String[]`，首次、变化及清空时记录 | 按定位、电梯运动故障、相机、遥控手柄排序，最后追加底盘和电梯的[启动限流故障](#启动限流故障)。空数组只表示检查项正常 |
| `/RealOutputs/AlertGroups/Power/errors` | `String[]`，Power 组高优先级告警 | 启动读失败时，正文包含 CAN 总线、设备号和最终错误名 |
| `/RealOutputs/Superstructure/RequestStatus`、`BlockedBy` | 当前请求状态及阻塞原因，变化时记录 | 没有请求时为 IDLE。拒绝记录一拍，随后显示当前项。成功后离开原目标可出现 SUCCESS 和 LEFT_TARGET |
| `/RealOutputs/Elevator/*` | `Goal`、`Position`、`Velocity`、`Volts`、`AtGoal`、`Initialized`、`FaultReason`（`NONE`、`DISCONNECTED`、`RESET_TIMEOUT`、`MOTION_TIMEOUT`） | AtGoal 表示当前进入位置和速度容差，未计算稳定时长。完成依据为本次请求结果 |
| `/RealOutputs/RobotState/RobotComponents` | `Pose3d[]`，恰好 9 项纯 robot-relative 组件位姿（model_0..8） | AdvantageScope 3D 机身+电梯伸缩；base 单独绑 `RobotState/Pose/FusedPose` 作父变换，不进数组、不输出重复字段；REPLAY 同路径重算 |
| `/RealOutputs/RobotState/GamePieces/<key>` | `Pose3d[]`，field-relative 道具位姿 | AdvantageScope 在 Poses 区域拖入字段后，点字段左侧 Edit field configuration 按钮，类型选 Game Piece，再在同一菜单顶部选 Variant 名称（如 2025 field 选 Coral/Algae、2026 field 选 Fuel）；同 key 多来源拼接，多 key 分开；已注册 key 全空时逐周期发空数组清残影；无 source 不输出；REPLAY 同路径从恢复输入重算 |

## 如何判断是这次动作

1. 确认工作区、命令和本次源日志。按 `/DriverStation/Enabled` 上升沿到下降沿切段，再保留禁用后到下次使能前的退出记录。按日志时间报告秒数，避免混用墙上时刻。[无人值守场景](../guidance/acceptance.md)还要核对输入会话和原始日志的 SIM 身份。
2. 日志按变化写入，读每周期要保留上次取值。缺少字段不能补成成功条件。禁用预览切到 arc 时，上一段 straight 的 SUCCESS 可能仍在。要找本段对应命令的 INITIALIZE 和 RUNNING、目标变化与实测运动，再判 FINISH 或 INTERRUPT。若当拍直接拒绝，记录实际原因和停车状态。
3. 手柄看 `/Driver/Connected` 与对应轴、按键的真实边沿。电梯需看本次新请求，单帧 AtGoal 可能来自旧目标。区分回中、断开和禁用。低频 NT 适合看进度，瞬时事件读源文件。解析同周期全部事件 JSON，比较事件字段、顺序和时间，不按对象键排列判差异。

## 回放与数据边界

回放走 AdvantageKit 原生 REPLAY 模式，输出在 `/ReplayOutputs/`；AdvantageKit WPILOGReader 会跳过旧 ReplayOutputs。日志用 AdvantageScope 查看。

日志不保存或恢复模块配置 JSON，不维护参数或轨迹哈希。标定版本是诊断元数据；重算使用当前代码和配置，设备输入仍以 `Logger.processInputs` 恢复的数据为准。

TagIds 与 TagCameraIndices 是新日志的必需输入，数组等长、索引指向 Cameras。单相机最新帧替换快照，无新帧保持，空帧或断连清空。REPLAY 按相同输入重建 TagPoses，不读取相机、仿真地图或旧格式补值。

没有独立 GroundTruth 的实车日志没有可用的真值误差样本。定位尚未初始化时的误差不能混入标称路径精度验收。

## NT / 源日志 / 回放路径对应

AdvantageKit 在 NT 实时发布时带 `/AdvantageKit/` 前缀，写盘 `.wpilog` 时去掉该前缀；回放输出在 `/ReplayOutputs/`。观测时按下表在 NT 与日志间对应同一字段：

| 来源 | 字段路径（以 `RobotState/Pose/FusedPose` 为例） |
| --- | --- |
| NT 实时 | `/AdvantageKit/RealOutputs/RobotState/Pose/FusedPose` |
| 源日志 `.wpilog` | `/RealOutputs/RobotState/Pose/FusedPose` |
| 回放日志 `.wpilog` | `/ReplayOutputs/RobotState/Pose/FusedPose` |

`/RealMetadata/*`（RobotMode、DriveCalibrationVersion 等）记录源日志的身份与标定版本，回放日志保留这些键并新增 `/ReplayMetadata/*`（`RobotMode=REPLAY` 等）。均用于诊断当前身份和实车日志匹配，不参与回放重建。

REPLAY 由 `WPILOGReader` 读源日志原始输入、`Logger.processInputs` 恢复，控制重算后写 `_replayed` 日志；AdvantageKit 会跳过旧 ReplayOutputs。

## 排障字段映射

按问题查对应字段，区分输入、定位、控制与设备执行：

| 现象 | 先看字段 |
| --- | --- |
| 定位不足 / 里程计漂移 | `RobotState/Pose/Quality`、`RobotState/Pose/OdometryOnly` |
| 视觉融合是否接受 | `Vision/<相机>/Decision`、`Vision/Frames` |
| 物理真值（仅 SIM） | `Simulation/GroundTruth`、`Simulation/TrueVelocity`（官方模型位姿） |
| 控制到点 vs 真值误差 | `Auto/TargetPose`、`RobotState/Pose/FusedPose`、`Simulation/GroundTruth` |
| 自动生命周期与中断 | `Scheduler/Events`、`Scheduler/Command`、`Scheduler/Event`、`Scheduler/Interruptor` |
| 自动结果与阶段 | `Auto/Result`、`Auto/Reason`、`Auto/Phase`、`Auto/GateIndex`、`Auto/Name` |
| 设备执行与请求 | `Drive/Request`、`Drive/State`、`RealOutputs/Drive/*` |
| 实车日志匹配运行 | `RealMetadata/RobotMode`、`RealMetadata/DriveCalibrationVersion`、`Auto/Name`、`Scheduler/Events` |

实车日志匹配运行的字段（RobotMode、Auto/Name、Scheduler/Events）已由本表覆盖。版本对应优先核对日志已有元数据与部署记录；当前 Robot.java 无 GitSHA/精确部署 commit，是明确缺口，不将当前 HEAD 当那次实测版本。

## 自动结果与驾驶摘要

`Auto/TargetPose` 是控制器按当前路线和进度采样的参考位姿。检查选对路线时，先按[练习场景](verification-scenarios.md#3-六个可执行场景)确定预期终点，再分别核对成功时的参考位姿和估计位姿。选错路线也可能让这两份日志彼此吻合。

`Auto/Result` 对应单段。新段开始时重置为 RUNNING。Hold 使用 HOLD，未知名称为 FAULT 和 UNKNOWN_ROUTE。缺文件、空样本、未知联盟、定位异常、卡门超时、请求失败、交接不连续和取消分别记在 `Auto/Reason`。禁用预览会更新 Name 和 Trajectory，上一段的结果不代表新选择已经运行。多段时结合 `Auto/Name`、`Auto/GateIndex`、`Scheduler/Events` 与 `Superstructure/RequestStatus`、`Superstructure/BlockedBy` 查看。上一段 SUCCESS 只说明它已停稳。若在等机构时超时，单段结果仍为 SUCCESS，实际是否续行要看下一段是否开始。

驾驶端可按 5 Hz 只取两个 NT 最新值。订阅 `/AdvantageKit/RealOutputs/RobotState/Health/Issues` 和 `/AdvantageKit/RealOutputs/Superstructure/BlockedBy`，调试再展开模块原始输入。复位中属于等待，空视觉帧不代表相机掉线。瞬态故障回看本地日志。其他客户端全量订阅时，总流量仍会增加。

### 启动限流故障

在 AdvantageScope 打开 `/RealOutputs/RobotState/Health/Issues`。每台读不到原限流配置的电机占一项，顺序与机构的 `LimitStatus` 数组一致。

| 故障码示例 | 含义 | 对应原始输入 |
| --- | --- | --- |
| `DRIVE_LIMIT_READ_FAILED/FL_STEER/RxTimeout` | 左前转向读取超时 | `/Drive/State/LimitStatus` 先行走（DRIVE）后转向（STEER），两组均按 FL、FR、BL、BR 排列 |
| `ELEVATOR_LIMIT_READ_FAILED/FOLLOWER/ConfigFailed` | 电梯从机读配置失败 | `/Elevator/Inputs/LimitStatus` 先主机（LEADER）后从机（FOLLOWER） |

只有 `BASELINE_` 开头的状态会生成这类故障码。单独的 `RxTimeout` 是运行中写入超时，旧日志缺字段时为 `MISSING`。这两种情况都不会生成启动故障码。

查 `/RealOutputs/AlertGroups/Power/errors` 定位总线和设备号。该电机继续使用设备原配置，换档、禁用或重连都不会恢复动态限流。排查设备与 CAN 连接后，重新启动机器人程序，确认读回成功并检查 `LimitConfirmedAmps`。回放时在 `/ReplayOutputs/RobotState/Health/Issues` 查看重算结果。回放不创建设备，设备告警看原日志的 `RealOutputs`。
