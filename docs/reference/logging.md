# 日志契约

核心输入每周期完整记录。显示降频可以减少仪表盘负担，不能裁掉高频批次、相机帧或身份字段。

| 路径 | 数据/单位 | 用途 |
| --- | --- | --- |
| `/RealMetadata/RobotMode`、DriveCalibrationVersion | 运行模式 / 标定版本 | 诊断当前身份，不用于回放重建；回放日志保留并新增 `/ReplayMetadata/` |
| `/DriverStation/*` | DSAttached、AllianceStation、RobotMode、OpMode、Enabled | 驾驶站附着、站位、模式、具体选项和使能。与元数据的 SIM / 实车身份分开 |
| `/Driver` | 摇杆、按钮、连接，含 `LateralAlign`、`Pathfind` | 旧日志缺键默认 false。Back 仅在桌面有可用地图时参与辅助仲裁。没有对位目标时仍记录左右面键，驾驶仲裁忽略这两个输入。联盟不在 IO 边界记录，由框架 `DriverStation/AllianceStation` 记录与回放 |
| `/Power/Inputs` | Version、Present、Connected、VoltageVolts、ControllerVolts、TotalCurrentAmps | Version=1 采用逐台供电电流。PDH 总电流只作对照，掉线时改用主控电压。旧版只有电压时按电压与动作推演，整表缺失时只看动作，两者均标 MissingInputs |
| `/Drive/State`、`/Elevator/Inputs` | SupplyCurrentAmps、SupplyAgeSeconds、SupplyValid、SupplyStatus | 带符号原值。前四行走、后四转向，组内 FL/FR/BL/BR，电梯主、从。原 DriveCurrentAmps、SteerCurrentAmps、StatorCurrentAmps、FollowerStatorCurrentAmps 仍为定子电流 |
| 同上 | LimitTargetAmps、LimitConfirmedAmps、LimitGeneration、LimitDurationMs、LimitStatus | 下一次输入采样记录单机目标、最后确认、目标代次、上次调用耗时和结果。NaN 未知，正无穷表示原上限未启用。`BASELINE` 表示启动读回成功，`BASELINE_<CTRE 返回名>` 表示最终读失败，`OK` 表示厂商写入成功。同一目标重试不增加代次，耗时只表示上一次调用，不能由代次推算尝试次数。回放只恢复诊断 |
| `/Field/Schema`、`/Field/LayoutId`、`/Field/Course` | 开局一次，回放按原场地恢复 | 普通任务用 Schema 2。短程专用 Schema 3，布局 practice-v3 且 Course 为 pathfind-short，恢复四个标签与短程目标。Schema 1 另读旧档位。字段全缺按早期 2026 Welded 回放，部分缺失、未知组合或版本报错 |
| `/RealOutputs/Simulation/Run/*` | Engine、Version、World、Vehicle、Start、Input、Exercise、Condition、Seed、Battery | 启动时本次模型与初态。Start 是摆车位置，之后 DS 换路线、定位重置均不改变车身位置。只在 SIM 写出 |
| 同上 | WheelGrip、WheelWearMm、FrameClearanceMm、Tire、SteerDragNm、SteerInertia、Underbody、DevicePeriod、StepSeconds | 全场抓地倍率、半径减少量和新轮梁高 mm、轮胎与转向参数、车底估算、设备周期和物理步长 s。机器人继续读本车的标称配置 |
| `/RealOutputs/Simulation/Physics/*` | Time、DeviceTime、AgeSeconds、Steps、PendingSeconds、DroppedSeconds、Overflow | 物理秒、最新设备回调时间 s、快照年龄 s、本批子步数、不足一步的余量 s、累计丢时 s 和溢出计数。对照传感器用 DeviceTime，对照接触用 Time，避免混用两种时钟 |
| 同上 | TimingMs、SolveMs、NativeMs | 快照间最大的回调间隔、设备读取、求解、回填耗时 ms。逐次回调的求解及原生调用耗时分别存成数组，计算分位数时展开数组 |
| 同上 | DriveTorqueNm、SteerTorqueNm、Azimuth、SteerRate | 传给物理模型的轮轴与转舵转矩 N·m、物理舵角 rad、舵角速度 rad/s。与 Drive/State 中设备端原始读数分开 |
| `/RealOutputs/Simulation/Physics/*` | MassKg、Inertia、WheelInertia、Radius、Friction、WheelAngle | 实际质量 kg，整车与轮轴惯量 kg·m²，物理半径 m，轮胎实际摩擦系数，连续轮角 rad。轮序 FL、FR、BL、BR |
| `/RealOutputs/Simulation/Physics/*` | WheelSpeed、Slip、LateralSlip、NormalNewtons、GripLimitNewtons、GripUsage | 轮轴 rad/s、接地点纵横滑速 m/s、末步轮载与牵引上限 N、牵引占比。接近 1 时一起看车体速度与轮速 |
| `/RealOutputs/Simulation/GroundTruth3d` | Pose3d | 机身原点。平面投影为 `GroundTruth`。`TrueVelocity` 为原点的机体系平面速度。转动时原点与质心速度可不同 |
| `/RealOutputs/Simulation/Physics/*` | MassCenter、MassCenterVelocity、VerticalSpeed、GroundedMask、RunValid、FirstFault | 场地系质心坐标 m、速度 m/s、竖直速度 m/s。轮胎支撑从低位到高位为 FL、FR、BL、BR。全零也可能由车架承重。任一车辆越过模型限制就记录首错 |
| `/RealOutputs/Simulation/Physics/*` | BodyParts、BodyGap、BodySupportNewtons、BodyOutline0–12、BodyAxles3d | 部件名、各部件的最小有符号间隙 m、向上支撑 N、各部件底面闭合折线和四个轮轴中心。前三项按同一部件序号，折线和轮轴用场地坐标 m |
| `/RealOutputs/Simulation/Physics/*` | BodyContacts3d、BodyContactParts、BodyContactTimes、BodyContactNormals、BodyContactImpulses、BodyContactFaces | 本批逐触点的位置、部件序号、物理子步时刻、单位法向、法向冲量 N·s、接触面位掩码。地面 1、坡口 2、斜面 4、脊顶 8、侧壁 16。与水平碰撞分开 |
| `/RealOutputs/Simulation/Physics/Step*` | Times、Poses3d、Center、CenterVelocity、VerticalSpeed、GroundedMask、BodyGap、BodyImpulse、BodySupport、BodyPart | 仅 `arena-ramp`。每批 `Steps` 项，逐步时刻、机身、质心位置与速度、支撑位。车底取全部部件最小间隙 m、合计法向和向上冲量 N·s、主要承重部件（无承重为 −1） |
| `/RealOutputs/Simulation/Physics/Step*` | Gap、NormalImpulse、TractionImpulse、WheelFaces、WheelAngle、WheelSpeed | 同批各 `4 × Steps` 项。先按时刻再按轮序。每轮最小间隙 m、法向与切向合量 N·s、承重面位掩码、连续轮角 rad 和轮速 rad/s。零步时不用上一批数据 |
| `/RealOutputs/Simulation/Arena/*` | Boundary、Solid0–23、Mark0–11、RampOutline、Tags、TagIds、Bumper、ContactCount、ContactMarker、ContactTime、ContactPair、ContactPhase、ContactImpulse、ContactPoint | 蓝方坐标。标签姿态与 ID 一一对应。Solid 是固定碰撞轮廓，Mark 只作标记，RampOutline 为直坡三维剖面和脊线。ContactCount 累计接触开始（BEGIN）次数；接触时间为物理子步 s，法向冲量为 N·s。物理输出只看源日志 |
| `/RealOutputs/Simulation/ImpactCar/*` | Pose、Pose3d、Bumper | 定时碰撞测试车的位姿和保险杠闭合框。单车运行时三项为空数组，不记录该车其余字段 |
| `/RealOutputs/Simulation/ImpactCar/*` | ElapsedSeconds、Request、Speed、AccelerationRequest、TorqueNm、Grip | 本次启动后的物理时间（每 0.1 s 更新，停用为 −1）、场地坐标请求速度和实际速率（m/s）、请求加速度（m/s²）、单轮转矩和最大轮胎牵引占比。接触看 Arena/ContactPair |
| `/RealOutputs/Simulation/ImpactCar/*` | MassKg、Radius、Friction、Volts、Amps、AmpHours | 质量 kg、轮半径 m、摩擦系数、独立电池电压和电流、已用容量 Ah |
| `/RealOutputs/Simulation/Optics/<相机>/*` | Actual、Nominal、CameraPose3d、ProjectedAt、ReportedAt、Sequence、Hidden、TargetCount、LatencyMs、LatencyStdDevMs、XYBaseMeters、XYFloorMeters | PhotonVision 的实装与标定外参分开，实际机位对应投影时刻。投影查历史和帧上报的曝光时刻均以 s 计。按相机与序号对照原帧及融合结果，不能用看见的目标数推断里程计接纳 |
| `/RealOutputs/Simulation/Battery/*` | Time、Duration、WrittenAt、RawVolts、BusVolts、BeforeVolts、TotalAmps、AmpHours、WattHours、Charge、SlowDropVolts | Time 是末次设备结算时间，WrittenAt 是主线程写入配电和主控后的时刻。Charge 和 SlowDropVolts 仅 AGM 有 |
| 同上 | SampleTimes、SampleAmps、SampleBeforeVolts、SampleVolts | 按设备结算顺序保留每次的时刻 s、负载 A、切换前后电压 V。用上一笔电流及前后端电压积分至下一次换载。主循环中可能结算多次 |
| `/RealOutputs/Simulation/Battery/*` | Devices、SignedAmps、DrawnAmps、DeliveredVolts、DeliveredAt、DeviceAh、DeviceWh、Fresh、AgeSeconds、Valid、RunValid | 4 行走、4 转向、2 电梯、常驻负载，单位 A、V、s。厂家仿真接受供电后记值，负流不抵扣。Fresh 失效保留上次有效负载。Valid 为本周期有效，RunValid 在每次启动后遇到无效读数、电压裁剪或超出模型范围即为假，直到下次启动。另查物理丢时与溢出 |
| `/RealOutputs/RobotState/Power/*` | Intent、Profile、Reason、VoltageVolts、SupplyCurrentAmps、ValidMotors、MotorCount、MissingInputs | 动作 NORMAL / ELEVATOR_UP，保护 CONSERVE / CRITICAL 优先。合计仅含有效正向取电，缺测时只报部分和。回放比较 `/ReplayOutputs/` 下同名字段 |
| `/RealOutputs/Drive/Power/*`、`/RealOutputs/Elevator/Power/*` | DriveAmps、SteerAmps、SupplyAmps 和 DriveCapAmps、SteerCapAmps、CapAmps | 分组取电合计与本周期各台候选上限。Cap 为 0 表示恢复原配置。实际确认看各台 LimitConfirmedAmps |
| `/Driver/*`、`/RealOutputs/Driver/ForwardDirection` | Forward、Left、Turn、ResetForward、RobotRelative、Pathfind 与驾驶前方 | 左杆前推 Forward 为正，右推 Left 为负。Start 与 LB 保留原始按键，已去除重设和临时切换。蓝方 0、红方 π rad，未知时只取零偏角。旧日志按新程序重算时检查输入相同、方向和调度的预期变化 |
| `/Drive/State` | 轮组、原始陀螺仪、采样数组、DAQ、电压/电流、5 Hz 温度/CAN 利用率和错误计数 | 不再依赖 Phoenix 已融合位姿重建定位；SIM 的 CAN 状态为 Unavailable |
| `/Vision/Frames/Measurements` | 按 IO 读取顺序记录的 `AprilTagFrame[]`，每帧 144 字节 | 相机索引、帧号、曝光、发布或接收时刻、同步年龄。`solution` 含三维整车位姿、参与标签数、距离、歧义、解算状态和航向来源。`noise` 保存本机的平移和航向误差系数与下限 |
| `/Vision/Frames/Methods` | 与 Measurements 一一对应的 `String[]` | 仅诊断[求解方法](../../src/main/java/frc/robot/subsystems/vision/AGENTS.md#求解约定)。例如两台相机都用 `MEGATAG1` 时，仍要看各帧的 `solution.headingSource` 才能区分普通单标签、优质单标签和多标签 |
| `/Vision/Frames` 下的相机状态 | Cameras、Connected、TagIds、TagCameraIndices、DroppedFrames | 逻辑名、对应的在线状态、最新可见标签及其相机索引、各路累计可观察掉帧数之和 |
| `/RealOutputs/Vision/<逻辑名>/Connected` | `Boolean`，逐相机逐周期 | 真实连接状态；Published ≠ Connected ≠ Accepted。Boolean 属于 Discrete Fields，dashboard 用 stripes 展示 |
| `/RealOutputs/Vision/<逻辑名>/TagPoses` | `Pose3d[]`，检测标签在场地布局中的完整位置和朝向 | 逐相机三维识别线；不依赖定位接受，每周期发布，空数组清除旧线 |
| `VisionSystemSim-main/Sim Field` | 仅 SIM：PhotonVision 标准 Field2d（经 Telemetry.log） | 机器人真值、本轮曝光相机位姿、apriltag、二维可见目标；估计显示使用 RobotState/Pose/FusedPose |
| CameraServer `sim-<代号>-<相机>-raw` / `-processed` | 仅 SIM：PhotonCameraSim 视频流（默认开） | 模拟相机画面；processed 流叠加标签检测角点/包围框，用 AdvantageScope Camera Streams 查看 |
| `/RealOutputs/Drive/*` | 融合过程诊断：FusionParameters、RejectedSamples、AcceptedVision、`Vision/<相机>/Decision`、PoseReset；控制：请求/执行速度、模块目标、ForceX/Y、Request | 融合由底盘完成，相机融合决定在 `Drive/Vision/<camera>/Decision`。`InitialMultiTagSeed` 表示禁用时初始化，`MultiTagReconfirmed` 表示短时缺样后复核，`SingleTagConverged` 和 `MultiTagConverged` 表示持续一致后放行。后面三种只做加权融合。同相机同周期多帧优先保留确认原因。同一曝光只有被选中的相机记录放行原因，其余按实际融合或重置后的历史边界记录 |
| `/RealOutputs/RobotState/Pose/*` | 位姿状态：FusedPose、OdometryOnly、Quality、Healthy、Precise，每周期一条；预测：PredictedPose、PredictionHorizonSeconds、PredictionInputAgeSeconds | `PoseState` 收到 `Drive` 发布的快照时记录状态；预测字段只在调用 `PoseState.predict` 时输出，目前没有生产调用方 |
| `/RealOutputs/Auto/*`、`Assist/*` | 目标、沿轨与横轨误差、航向、反馈、结果 | 生命周期、连续段、收敛、失败原因。练习路线另核对 TrajectoryName、SpeedLimit、AccelerationLimit、RedRejected 和 PreviewRejected。双 8 交叉点看 Phase 对应的目标。固定路线 ReferenceSpeedMps 来自同一时相的场地平移速度模长，退出归零。提前过门当拍仍记录采样时相，下一拍从门继续 |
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

1. 确认工作区、命令和本次源日志。按 `/DriverStation/Enabled` 上升沿到下降沿切段，再保留禁用后到下次启动前的退出记录。按日志时间报告秒数，避免混用墙上时刻。[无人值守场景](../guidance/acceptance.md)还要核对输入会话和原始日志的 SIM 身份。
2. 日志按变化写入，读每周期要保留上次取值。缺少字段不能补成成功条件。禁用预览切到 arc 时，上一段 straight 的 SUCCESS 可能仍在。要找本段对应命令的 INITIALIZE 和 RUNNING、目标变化与实测运动，再判 FINISH 或 INTERRUPT。若当拍直接拒绝，记录实际原因和停车状态。
3. 手柄看 `/Driver/Connected` 与对应轴、按键的真实边沿。电梯需看本次新请求，单帧 AtGoal 可能来自旧目标。区分回中、断开和禁用。低频 NT 适合看进度，瞬时事件读源文件。解析同周期全部事件 JSON，比较事件字段、顺序和时间，不按对象键排列判差异。

## 回放与数据边界

回放走 AdvantageKit 原生 REPLAY 模式，输出在 `/ReplayOutputs/`。WPILOGReader 跳过旧 ReplayOutputs。回放只恢复传感器和驾驶站等输入，不装配 MuJoCo。分析碰撞、轮载或飞坡时用 AdvantageScope 打开本次 SIM 原始日志。实际位置来自桌面设备层写出的 Simulation，接入或断开 AdvantageScope 不影响控制。

日志不保存或恢复模块配置 JSON，不维护参数或轨迹哈希。标定版本是诊断元数据；重算使用当前代码和配置，设备输入仍以 `Logger.processInputs` 恢复的数据为准。

`cameraIndex` 指向同一批的 Cameras。按逻辑名对照相机，不能假设不同配置或模式下数组下标相同。PhotonVision 的 `publishTime` 是发布时刻，Limelight 的是本地接收时刻，后者的 `timeSyncAge` 用 −1 表示未知。融合一律用 `captureTime`。无解时保留时刻和状态，`headingSource=NONE`，零占位位姿不参与融合。

视觉回放和查询只支持当前输入格式。`/Vision/Frames/Measurements` 为空数组表示本周期没有新帧。缺少此字段的日志不能用于重算视觉定位。检查航向来源可用 `wpilog_query.py stats 日志 --field '/Vision/Frames/Measurements[0].solution.headingSource'`，其中 `[0]` 是这批的第一帧，具体相机看 `cameraIndex`。

TagIds 与 TagCameraIndices 是必需输入，数组等长、索引指向 Cameras。单相机最新帧替换快照，无新帧保持，空帧或断连清空。REPLAY 按相同输入重建 TagPoses，无需访问相机或仿真地图。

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

## 机构请求与反馈

[容器](../../src/main/java/frc/robot/RobotContainer.java)在调度前读输入，调度后发布上层请求状态。先按[本次动作](#如何判断是这次动作)核对事件和时段。不同机构按各自实现找对应证据，不预设有相同字段。

| 现有电梯证据 | 如何解释 |
| --- | --- |
| `/Driver/DpadUp`、`DpadDown`，`/RealOutputs/Superstructure/State`、`RequestStatus`、`BlockedBy` | 遥控看连接、使能和新按键。自动从调用方找请求。拒绝可能只显示一拍，待处理项可暂时代替当前项显示。日志没有逐请求唯一编号，快速替换或证据不足时注明无法归属 |
| `/Elevator/Inputs/Connected`、`Initialized`、`ResetTimedOut`、`PositionMeters`、`VelocityMps` | 核对当次复位、连接和故障。位置 m，速度 m/s。`/RealOutputs/Simulation/Elevator/Position` 与 `Elevator/Position` 同源，组件画面也由同一读数计算 |
| `/Elevator/Inputs/AppliedVolts`、`FollowerVolts`、`StatorCurrentAmps`、`FollowerStatorCurrentAmps` | 主从实际读回的电压 V 与定子电流 A，按安装和跟随方向解释。结合供电有效性、`LimitStatus` 和 `LimitConfirmedAmps`。限流目标不代表已应用或已经触发限流 |
| `/RealOutputs/Elevator/Goal`、`AtGoal`、`FaultReason` | 读取输入时记录当时的目标（m），没有设备内部逐点规划曲线。切换动作当拍可能仍指向旧目标。`AtGoal` 没有检查稳定时间，也不能单独证明复位完成 |

先确认新目标，再按[机构实现](../../src/main/java/frc/robot/subsystems/elevator/Elevator.java)和对应配置找位置与速度同时满足条件的区间。以该次请求的成功记录核实稳定完成，不能只拿两条变化记录逆推去抖器。回到 IDLE 后保持目标可能重新锁定。`SUCCESS` 与 `LEFT_TARGET` 可同时出现，[当前就绪](../../src/main/java/frc/robot/superstructure/Superstructure.java#L98)还要核对原目标、动作是否仍有效和阻塞原因。没有独立 `ready()` 日志。下一动作是否执行还要看调用方和输出。

## 底盘标定

按[本次动作](#如何判断是这次动作)找区间。先核对源文件 `/RealMetadata/RobotMode`、`/RealMetadata/DriveCalibrationVersion` 和现场车号、部署记录，再看 `/DriverStation/Enabled`、`/DriverStation/OpMode` 及 `/RealOutputs/Scheduler/Events`。`RealOutputs` 前缀也出现在 SIM 中。标定版本无法确定部署提交。

| 源日志字段 | 含义与核对方式 |
| --- | --- |
| `/RealOutputs/SysId/Steer`、`RequestedVolts` | [CharacterizeDrive](../../src/main/java/frc/robot/commands/drive/CharacterizeDrive.java) 的轴向与请求电压，true 为转向。反馈看 `/Drive/State/SteerVolts`、`DriveVolts`（V） |
| `/RealOutputs/SysId/State`、`Elapsed`、`Result` | `quasistatic` 或 `dynamic` 与 `-forward` 或 `-reverse` 组合，Elapsed 为秒。退出 State 回到 `none`，结果为 `COMPLETE`、`FAULT` 或 `CANCELLED` |
| `/RealOutputs/Calibration/AccumulatedYawRadians`、`WheelRadiusMeters` | `WheelRadius` 模式下 [WheelRadiusCalibration](../../src/main/java/frc/robot/commands/drive/WheelRadiusCalibration.java) 累计有符号转角（rad）和四轮半径（m），按控制周期计算，顺序为左前、右前、左后、右后 |
| `/RealOutputs/Calibration/Result` | 新请求从 RUNNING 和空半径开始。每拍须有四角与航向同批的新原始样本。累计转角绝对值达到 4π 且四角行程可用才 COMPLETE。30 s 超时、故障或取消均停车并清空半径。见[实车限制](../guidance/calibration.md#有效轮半径) |
| `/RealOutputs/Response/*` | Test、Start、Result、Elapsed（s）、Step、Degrees（°）、TargetMeters、TravelMeters、LateralMeters（m）、SpeedMps。每次只读本次试验适用的量，转向看角度，正反行走看起步坐标系的纵横位移与速度。结束核对 Drive/Request 为 Idle |

取消会覆盖退出结果。先找本次命令的 INITIALIZE、过程数据和 FINISH 或 INTERRUPT。按变化记录时相同结果可能不重写。仅有延续的值不能证明本次成功，无法归属就标明缺口。多次运行分开列，不能把前一次半径配给后一次退出。

### 底盘闭环与电压时序

- 正常速度控制查 `/RealOutputs/Drive/Request`、`RequestedVelocity`、`ExecutableVelocity` 和 `ModuleTargets`。后者来自生成器。`/Drive/State/ModuleTargets`、`ModuleVelocities`、`ModulePositions` 来自 Phoenix 状态快照，用 `TimestampSeconds` 和实测运动核对。比较相应轮的速度（m/s）与方位（角度统一到 rad）。确认实际请求、目标优化和反向等效表示，不能假设两组目标同拍一致。制动、空闲或 SysId 期间旧速度目标可能仍显示。
- [DriveIOPhoenix](../../src/main/java/frc/robot/subsystems/drive/DriveIOPhoenix.java) 为电压和定子电流申请 50 Hz，另有总线优化。实际刷新需核实。`DriveVolts` 与 `SteerVolts` 为每周期读到的四轮缓存值，没有逐电压信号时间戳。原始转数按下方批次记录。不能把每个高频点当作一次独立电压采样，也不能从写盘次数推出设备频率。请求在调度中发出，反馈在调度前读取。时间偏移足以改变结论时只报告限制。

### 分轴反馈

`RealMetadata/DriveControl` 是请求的输出配置。`/Drive/State` 中下列数据按行走四台、转向四台排列，每组依次为 FL、FR、BL、BR。

| 字段 | 如何判读 |
| --- | --- |
| ControllerSetup | 8 条启动诊断。成功只记设备 ID、选定输出与结果，如 `ID=1 Voltage OK`。读回失败记最终返回码，增益不符附 Slot0 实际值。旧日志仍可回放，依赖成功行内参数、许可或传动比明细的外部工具需调整 |
| SetupVerified、ControlFault | 分别表示全车启动配置是否核验通过、运行故障是否锁存。实际输出模式查 ControlMode。若启动被拒绝，直接查启动错误中的设备 ID 和原因，见[分轴准入](../guidance/ctre-integration.md#3-模式与资源) |
| TorqueCurrentAmps、ClosedLoopReference、ClosedLoopError、ControlMode | 每项 8 个值。分别是带符号扭矩电流 A、控制器参考、误差和实际模式。行走速度环以转子圈/s 计，转向位置环以轮组圈计。开环、禁用和锁轮时不能沿用上次闭环参考 |
| FeedbackFrequencyHz、FeedbackStatus、FeedbackTimestampSeconds | 每项 32 个值。第 i 台从 4i 起依次为电流、参考、误差、模式。前三项申请 100 Hz，模式 50 Hz，按优化后的实际频率、状态和每信号时间核对。响应试验要求 OK，年龄 −20 到 60 ms，模式切换留 100 ms |

只按新时间戳数样本。缺项、控制模式不符、掉线、复位或参考不可信时停下，保留未完成结果。按[试验卡](../guidance/drive-validation.md)区分闭环响应、开环电压和外测。实车 CAN 负载、硬件许可和增益仍需逐车核对。

### 原始转数批次

[DriveIOPhoenix](../../src/main/java/frc/robot/subsystems/drive/DriveIOPhoenix.java) 每周期提交一批 `/Drive/State/` 输入。令 `n` 为本批 `SampleTimestamps`（秒）的长度，`i` 从 0 到 `n-1`，`j` 按 FL、FR、BL、BR 取 0 到 3。

| 字段 | 长度 | 同一采样点怎样读 |
| --- | --- | --- |
| `SampleYawRadians`、`SampleValid`、`SampleRawValid` | 各 n | 下标 i 对应航向（rad）、位置样本有效性、原始转数和陀螺信号的状态与时效。后两者独立 |
| `SampleDriveRotorRotations`、`SampleSteerRotations` | 各 4n | 同取 `4*i+j`，分别为行走电机转子圈数、模块转向圈数 |
| `SampleSignalTimestamps` | 9n | 单位秒。`9*i+2*j` 是行走信号，下一项是转向信号，`9*i+8` 是航向信号。当前 IO 对各信号与该点时间之差要求在 15 ms 内 |

用[观测流程](../../.agents/skills/frc-observe/SKILL.md)查区间。需要逐点计算时用临时 RobotPy SDK 按日志周期还原原数组，再按采样时间切段。只在同一批次内配对，检查长度、有限值、时序和重复点。空批无样本，无法配对的批次列为缺口。不要按各字段第几次写盘拼接，也不要把保持的旧数组重复计数。耦合判读同时看 `/RealOutputs/RobotState/Pose/Healthy`、位置和原始标记，按[测量流程](../guidance/calibration.md#2-测量流程)分轮计数。

## 排障字段映射

按问题查对应字段，区分输入、定位、控制与设备执行：

| 现象 | 先看字段 |
| --- | --- |
| 定位不足 / 里程计漂移 | `RobotState/Pose/Quality`、`RobotState/Pose/Precise`、`RobotState/Pose/OdometryOnly`。VISION 表示近期融合过视觉，精确对位另需健康且已[确认场地基准](../guidance/localization-walkthrough.md#8-健康与质量)。已接受一帧视觉时，Precise 仍可能为 false |
| 视觉融合是否接受 | `Vision/<相机>/Decision` 的 Published 表示通过相机筛选。查底盘是否融合和放行看 `Drive/Vision/<相机>/Decision`，查原帧看 `Vision/Frames`。同一组相机结果冲突时仍可能记录 `Accepted`，表示参与融合。检查是否放行要看 `RobotState/Pose/Precise` 和[同曝光规则](../guidance/localization-walkthrough.md#8-健康与质量) |
| 物理真值（仅 SIM） | `Simulation/GroundTruth3d`、`Simulation/GroundTruth`、`Simulation/TrueVelocity`（MuJoCo 车身真值和机体系速度） |
| 控制到点 vs 真值误差 | `Auto/TargetPose`、`RobotState/Pose/FusedPose`、`Simulation/GroundTruth` |
| 自动生命周期与中断 | `Scheduler/Events`、`Scheduler/Command`、`Scheduler/Event`、`Scheduler/Interruptor` |
| 自动结果与阶段 | `Auto/Result`、`Auto/Reason`、`Auto/Phase`、`Auto/GateIndex`、`Auto/Name` |
| 设备执行与请求 | `Drive/Request`、`Drive/State`、`RealOutputs/Drive/*` |
| 实车日志匹配运行 | `RealMetadata/RobotMode`、`RealMetadata/DriveCalibrationVersion`、`Auto/Name`、`Scheduler/Events` |

实车日志匹配运行的字段（RobotMode、Auto/Name、Scheduler/Events）已由本表覆盖。版本对应优先核对日志已有元数据与部署记录；当前 Robot.java 无 GitSHA/精确部署 commit，是明确缺口，不将当前 HEAD 当那次实测版本。

## 固定轨迹试调

按 `boot + window + trial` 找申请，再用 `run` 对齐 [Tuning Utility](../../src/main/java/frc/robot/opmode/utility/TuningOpModes.java) 的启动区间和 `Scheduler/Events`。本节输出在 NT 前缀 `/AdvantageKit/RealOutputs/` 下。

| 想知道什么 | 查看 |
| --- | --- |
| 网络收到了什么 | `/Tunables/Course/Request/tune` 一条完整的 v1 字符串。`/value` 是网络回显，停写后可能保留。原始输入在源日志 `/CourseTuning/`，含 Schema、Mode、Team、Boot、Registered、Revision、Request、Length 和 Oversized。 |
| 可以启动吗 | `CourseTuning/Receipt` 一条 JSON 包含身份、路线、档位、序号、原因和两项参数。禁用时 OPEN → PENDING → ACCEPTED。候选仅在续发有效时可用。过期、冲突、改选必须重新申请。 |
| 跟随器用了什么 | 查 `CourseTuning/Applied`、`Run`、`KpXy`、`KpHeading`，以 [FollowTrajectory](../../src/main/java/frc/robot/commands/drive/FollowTrajectory.java) 创建跟随器时的 APPLIED 快照为准。数值会保留，应同时核对 Applied、当前试次和状态。用 `Auto/SpeedLimit` 和 `Auto/AccelerationLimit` 复核原限制。 |
| 中途写入或失败 | `CourseTuning/InputReason` 记录过期包、无效输入和运行中忽略。`CourseTuning/LastEnded` 与 `Auto/Result`、`Auto/Reason`、`Drive/Request` 区分完成、取消和停车。无有效申请的专用入口为 `FAULT / TUNING_REJECTED`。 |

回放用 `/RealMetadata/CourseTuningSchema` 和源输入重算。没有协议的旧日志仍按原入口运行。有版本标记却缺字段或版本未知时应报告输入错误。回放不注册 Tunable，不把源回执当作控制输入。离线按完整循环取数，稀疏在线曲线只作辅助。

## 自动结果与驾驶摘要

`Auto/TargetPose` 是控制器按当前路线和进度采样的参考位姿。检查选对路线时，先按[练习场景](verification-scenarios.md#3-可执行场景)确定预期终点，再分别核对成功时的参考位姿和估计位姿。选错路线也可能让这两份日志彼此吻合。

`Auto/Result` 对应单段。新段开始时重置为 RUNNING。Hold 使用 HOLD，未知名称为 FAULT 和 UNKNOWN_ROUTE。固定训练在未审核地图上预览看 `PreviewReason=UNREVIEWED_LAYOUT`，未加载的入口不能执行。缺文件、空样本、未知联盟、定位异常、卡门超时、请求失败、交接不连续和取消分别记在 `Auto/Reason`。禁用预览会更新 Name 和 Trajectory，上一段的结果不代表新选择已经运行。多段时结合 `Auto/Name`、`Auto/GateIndex`、`Scheduler/Events` 与 `Superstructure/RequestStatus`、`Superstructure/BlockedBy` 查看。上一段 SUCCESS 只说明它已停稳。若在等机构时超时，单段结果仍为 SUCCESS，实际是否续行要看下一段是否开始。

赛前 `example` 在 `Auto/Example` 记录整次往返的阶段。OUT 是去程，WAITING 表示停车等电梯，BACK 是返程。两段都完成才记 SUCCESS，取消或任一条件不满足时记 INCOMPLETE。结合当次 `DriverStation/OpMode` 阅读，切换其他模式后该键会保留上次值。

驾驶端可按 5 Hz 只取两个 NT 最新值。订阅 `/AdvantageKit/RealOutputs/RobotState/Health/Issues` 和 `/AdvantageKit/RealOutputs/Superstructure/BlockedBy`，调试再展开模块原始输入。复位中属于等待，空视觉帧不代表相机掉线。瞬态故障回看本地日志。其他客户端全量订阅时，总流量仍会增加。

### 动态寻路

先按 `DriverStation/OpMode`、使能沿和 `Scheduler/Events` 定位本次 `PathfindToPose`。`AUTO` 和 `TELEOP` 共享一组结果，退出后保留。禁用预览看 `ReadyReason`，正在运行看 `Stage`，退出后看 `Result` 和 `Reason`。[实测场景](verification-scenarios.md#动态寻路)列出判据。

| 原始输入或输出前缀 | 字段 | 读法 |
| --- | --- | --- |
| `/Pathfinding/Map/` | LayoutId、Json、ReadError、Version、Practice、Matched | 版本 1 增加场地参数原文和布局原图核对结果。旧单点日志按对应布局补足目标与校验点。启动时一次，完整布局 ID、原始 navgrid 文本和读取错误。和 `/Field/Schema`、`/Field/LayoutId` 一起恢复 |
| `/Pathfinding/Editor/<任务>/` | Source、Error | 装配时记录编辑文件和读取错误。回放不读本地点文件。解析失败看 `Pathfinding/InvalidTask/<任务>` |
| `/RealOutputs/Pathfinding/` | ReferenceSpeedMps | 当前参考的场地平移速度模长 m/s。与本拍 TargetPose 同源，退出归零。旧短程日志的虚拟边界和制动参数仅作历史证据，当前按通用约束重算。同格旧起点仍记 WRONG_START，最多刷新一次，原请求和超时不变 |
| `/Pathfinding/Inputs/` | NewPath、Points、Error、Request、Interval | 每拍候选是否到达、原始 Translation2d[]（m）、库错误。新结果允许为空。含库可能单独给出的末端锚点。读取发生在发布定位之后、调度之前 |
| `/RealOutputs/Pathfinding/` | MapFile、MapReady、MapError、Ready、ReadyReason、PreviewPose | MapFile 只在 SIM 记录实际文件路径。地图可用后再查预览和请求当拍的就绪情况，运行状态以 Stage 为准 |
| 同上 | SpeedLimit、AccelerationLimit、OmegaLimit、AngularAccelerationLimit | 请求开始时的底盘单轴上界，依次为 m/s、m/s²、rad/s、rad/s²。局部曲率和编辑区间可进一步收紧。比较 Drive/RequestedVelocity、ExecutableVelocity 与实测速度确认实际输出 |
| 同上 | Waypoints、Requirements、Interval、Passed、ActionGate | 有序目标、门约束、预检到的区间、已过门数、最近触发动作的门号。门从 1 开始，动作失败看 Reason，运行中以 Auto/GateIndex 对齐 |
| 同上 | Source、RequestId、Stage、StartPose、GoalPose、Trajectory、TargetPose | RequestId 只计通过准入的请求，不能据此推断后台结果归属。阶段为 PREVIEW、INACTIVE、WAITING、FOLLOWING、SETTLING、WAITING_ACTION 或 EXIT。位姿为场地 Pose2d，轨迹为 Pose2d[]，位置 m、朝向 rad |
| 同上 | WaitSeconds、RejectReason、GenerationError、ErrorMeters、Result、Reason | 最后一次拒绝候选的原因与最终结果分别保留。ErrorMeters 为平移跟随偏差，≤ 0.40 m 的就近停车用偏离起终点线段的距离。手动推杆接管是 MANUAL_OVERRIDE，松开、禁用和断连是 CANCELLED，其他分 SUCCESS、TIMEOUT、FAULT |
| 同上 | SubmitMs、ReceiveMs、ValidateMs、GenerateMs、StepMs | 主线程实耗，单位 ms。StepMs 包含校验和建轨，接收另计。只在对应操作时更新，不能累加上一拍的旧值或作为控制输入 |

禁用预览显示目标和就绪情况，多点任务另有点序与约束。自动接受轨迹后再填 `Auto/Trajectory`、`Duration` 和 `Gates`。单目标为一个终点门，三桩为 16 个门，`TrajectoryName` 为空。手动只写寻路组。三桩用 `Auto/Gates` 首次为 16 标记交付，交付当拍底盘为 Idle，下一拍进入 FOLLOWING。整圈数取自编辑源，`Pathfinding/Requirements` 的点描述中可看 `extraTurns`。旧八门日志按原编辑源和切向表重建，点描述会补零圈。要核算实际圈数，逐拍累加真值航向的最短角差。回放从输入重建时间轨迹，既不读本机地图也不启动搜索线程。旧日志没有地图或 Back 输入时，寻路关闭。对比调度事件用解析后的 JSON 顺序和时刻，主线程实耗和仿真真值单列。停车看 `Drive/Request`，Idle 和 Brake 时之前的 RequestedVelocity 可能保留。

### 启动限流故障

在 AdvantageScope 打开 `/RealOutputs/RobotState/Health/Issues`。每台读不到原限流配置的电机占一项，顺序与机构的 `LimitStatus` 数组一致。

| 故障码示例 | 含义 | 对应原始输入 |
| --- | --- | --- |
| `DRIVE_LIMIT_READ_FAILED/FL_STEER/RxTimeout` | 左前转向读取超时 | `/Drive/State/LimitStatus` 先行走（DRIVE）后转向（STEER），两组均按 FL、FR、BL、BR 排列 |
| `ELEVATOR_LIMIT_READ_FAILED/FOLLOWER/ConfigFailed` | 电梯从机读配置失败 | `/Elevator/Inputs/LimitStatus` 先主机（LEADER）后从机（FOLLOWER） |

只有 `BASELINE_` 开头的状态会生成这类故障码。单独的 `RxTimeout` 是运行中写入超时，旧日志缺字段时为 `MISSING`。这两种情况都不会生成启动故障码。

查 `/RealOutputs/AlertGroups/Power/errors` 定位总线和设备号。该电机继续使用设备原配置，换档、禁用或重连都不会恢复动态限流。排查设备与 CAN 连接后，重新启动机器人程序，确认读回成功并检查 `LimitConfirmedAmps`。回放时在 `/ReplayOutputs/RobotState/Health/Issues` 查看重算结果。回放不创建设备，设备告警看原日志的 `RealOutputs`。
