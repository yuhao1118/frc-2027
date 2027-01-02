# 日志契约

核心输入每周期完整记录。显示降频可以减少仪表盘负担，不能裁掉高频批次、相机帧或身份字段。

| 路径 | 数据/单位 | 用途 |
| --- | --- | --- |
| `/RealMetadata/RobotMode`、DriveCalibrationVersion | 运行模式 / 标定版本 | 诊断当前身份，不用于回放重建；回放日志保留并新增 `/ReplayMetadata/` |
| `/RealMetadata/BuildDate`、GitSHA、GitDate、GitBranch、GitDirty | 构建时间、提交、提交时间、分支、修改状态 | [定位比赛代码](#比赛场次与构建版本)，时间为 UTC |
| `/SystemStats/TeamNumber`、EpochTime、EpochTimeValid | 队号、Unix 时间（微秒）、时钟有效性 | 按车和有效时间核对不同文件 |
| `/DriverStation/FMSAttached`、EventName、MatchType、MatchNumber、ReplayNumber | FMS 连接、赛名、类型、场号、重赛号 | 随驾驶站输入变化，同一文件可有多场 |
| `/DriverStation/*` | DSAttached、AllianceStation、RobotMode、OpMode、Enabled | 驾驶站连接、站位、模式、具体选项和启动状态。与元数据的 SIM / 实车身份分开 |
| `/Driver` | 摇杆、按钮、连接，含 `LateralAlign`、`Pathfind` | Back 有可用地图时参与辅助仲裁。没有对位目标时仍记录左右面键，驾驶仲裁忽略这两个输入。联盟不在 IO 边界记录，由框架 `DriverStation/AllianceStation` 记录与回放 |
| `/Power/Inputs` | Connected、VoltageVolts、ControllerVolts、TotalCurrentAmps | PDH 总电流只作对照。PDH 断连或电压无效时改用主控电压。两路均失效当拍进入 CRITICAL。`MissingInputs` 表示逐台电机取电数据不全 |
| `/Drive/State`、`/Elevator/Inputs` | SupplyCurrentAmps、SupplyAgeSeconds、SupplyValid、SupplyStatus | 带符号原值。前四行走、后四转向，组内 FL/FR/BL/BR，电梯主、从。原 DriveCurrentAmps、SteerCurrentAmps、StatorCurrentAmps、FollowerStatorCurrentAmps 仍为定子电流 |
| 同上 | LimitTargetAmps、LimitConfirmedAmps、LimitGeneration、LimitDurationMs、LimitStatus | 下一次输入采样记录单机目标、最后确认、目标代次、上次调用耗时和结果。NaN 未知，正无穷表示原上限未启用。`BASELINE` 表示启动读回成功，`BASELINE_<CTRE 返回名>` 表示最终读失败，`OK` 表示厂商写入成功。同一目标重试不增加代次，耗时只表示上一次调用，不能由代次推算尝试次数。回放只恢复诊断 |
| `/Field/World`、`/Field/LayoutId`、`/Field/Definition` | 开局记录场地、版型和 WPILib Field JSON 原文 | 同版回放从原文恢复尺寸与标签，策略坐标随程序。只支持同版日志 |
| `/RealOutputs/Simulation/Run/*` | Engine、Version、World、Vehicle、Start、Input、Exercise、Condition、Seed、Battery | 启动时本次模型与初态。单点用 PATHFIND，三桩和重启用 THREE_POST。Start 是摆车位置，之后 DS 换路线、定位重置均不改变车身位置。只在 SIM 写出 |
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
| `/RealOutputs/Simulation/Arena/*` | Boundary、Solid0–23、Mark0–11、RampOutline、Tags、TagIds、Bumper、ContactCount、ContactMarker、ContactTime、ContactPair、ContactPhase、ContactImpulse、ContactPoint | 场地中心坐标。标签姿态与 ID 一一对应。Solid 是固定碰撞轮廓，Mark 只作标记，RampOutline 为直坡三维剖面和脊线。ContactCount 累计接触开始（BEGIN）次数；接触时间为物理子步 s，法向冲量为 N·s。物理输出只看源日志 |
| `/RealOutputs/Simulation/ImpactCar/*` | Pose、Pose3d、Bumper | 定时碰撞测试车的位姿和保险杠闭合框。单车运行时三项为空数组，不记录该车其余字段 |
| `/RealOutputs/Simulation/ImpactCar/*` | ElapsedSeconds、Request、Speed、AccelerationRequest、TorqueNm、Grip | 本次启动后的物理时间（每 0.1 s 更新，停用为 −1）、场地坐标请求速度和实际速率（m/s）、请求加速度（m/s²）、单轮转矩和最大轮胎牵引占比。接触看 Arena/ContactPair |
| `/RealOutputs/Simulation/ImpactCar/*` | MassKg、Radius、Friction、Volts、Amps、AmpHours | 质量 kg、轮半径 m、摩擦系数、独立电池电压和电流、已用容量 Ah |
| `/RealOutputs/Simulation/Optics/<相机>/*` | Actual、Nominal、CameraPose3d、ProjectedAt、ReportedAt、Sequence、Hidden、TargetCount、LatencyMs、LatencyStdDevMs、XYBaseMeters、XYFloorMeters | PhotonVision 的实装与标定外参分开，实际机位对应投影时刻。投影查历史和帧上报的曝光时刻均以 s 计。按相机与序号对照原帧及融合结果，不能用看见的目标数推断里程计接纳 |
| `/RealOutputs/Simulation/Battery/*` | Time、Duration、WrittenAt、RawVolts、BusVolts、BeforeVolts、TotalAmps、AmpHours、WattHours、Charge、SlowDropVolts | Time 是末次设备结算时间，WrittenAt 是主线程写入配电和主控后的时刻。Charge 和 SlowDropVolts 仅 AGM 有 |
| 同上 | SampleTimes、SampleAmps、SampleBeforeVolts、SampleVolts | 按设备结算顺序保留每次的时刻 s、负载 A、切换前后电压 V。用上一笔电流及前后端电压积分至下一次换载。主循环中可能结算多次 |
| `/RealOutputs/Simulation/Battery/*` | Devices、SignedAmps、DrawnAmps、DeliveredVolts、DeliveredAt、DeviceAh、DeviceWh、Fresh、AgeSeconds、Valid、RunValid | 4 行走、4 转向、2 电梯、常驻负载，单位 A、V、s。厂家仿真接受供电后记值，负流不抵扣。Fresh 失效保留上次有效负载。Valid 为本周期有效，RunValid 在每次启动后遇到无效读数、电压裁剪或超出模型范围即为假，直到下次启动。另查物理丢时与溢出 |
| `/RealOutputs/RobotState/Power/*` | Intent、Profile、Reason、VoltageVolts、SupplyCurrentAmps、ValidMotors、MotorCount、MissingInputs | 动作 NORMAL / ELEVATOR_UP，保护 CONSERVE / CRITICAL 优先。合计仅含有效正向取电，缺测时只报部分和。回放比较 `/ReplayOutputs/` 下同名字段 |
| `/RealOutputs/Drive/Power/*`、`/RealOutputs/Elevator/Power/*` | DriveAmps、SteerAmps、SupplyAmps 和 DriveCapAmps、SteerCapAmps、CapAmps | 分组取电合计与本周期各台候选上限。Cap 为 0 表示恢复原配置。实际确认看各台 LimitConfirmedAmps |
| `/Driver/*`、`/RealOutputs/Driver/ForwardDirection` | Forward、Left、Turn、ResetForward、RobotRelative、Pathfind 与驾驶前方 | 左杆前推 Forward 为正，右推 Left 为负。Start 与 LB 保留原始按键，已去除重设和临时切换。蓝方 0、红方 π rad，未知时只取零偏角。回放核对输入、方向和调度 |
| `/Drive/State` | 轮组、原始陀螺仪、采样数组、DAQ、电压/电流、5 Hz CAN 利用率和错误计数 | 不再依赖 Phoenix 已融合位姿重建定位；SIM 的 CAN 状态为 Unavailable |
| `/Vision/Frames/Measurements` | 按 IO 读取顺序记录的 `AprilTagDetectionFrame[]`，每帧 144 字节 | 相机索引、帧号、曝光、发布或接收时刻、同步年龄。`solution` 含三维整车位姿、参与标签数、距离、歧义、解算状态和航向来源。`noise` 保存本机的平移和航向误差系数与下限 |
| `/Vision/Objects/Cameras` | `ObjectCamera[]` | 启动时记录已装物体镜头的帧索引、安装变换、用途、空帧策略和标定。未装时为空数组，回放按相同配置装配 |
| `/Vision/Frames/ObjectDetections` | `ObjectDetectionFrame[]`，每框 64 字节 | 相机索引、序号、曝光、发布、同步年龄、类别、置信度、yaw 和 pitch 度数。同一曝光可有多个框，类别 −1 表示空帧，空数组表示没有新帧 |
| `/RealOutputs/RobotState/Obstacles/` | Centers、CaptureTime | 同一次曝光的场地车心 `Translation2d[]` 和曝光秒。无有效观测时为空数组和 NaN。仅用于对照，回放从检测帧重算 |
| `/Vision/Frames/Methods` | 与 Measurements 一一对应的 `String[]` | 仅诊断[求解方法](../../src/main/java/frc/robot/subsystems/vision/AGENTS.md#求解约定)。例如两台相机都用 `MEGATAG1` 时，仍要看各帧的 `solution.headingSource` 才能区分普通单标签、优质单标签和多标签 |
| `/Vision/Frames` 下的相机状态 | Cameras、Connected、TagIds、TagCameraIndices、DroppedFrames | 逻辑名、对应的在线状态、最新可见标签及其相机索引、各路累计可观察掉帧数之和 |
| `/RealOutputs/Vision/<逻辑名>/Connected` | `Boolean`，逐相机逐周期 | 真实连接状态；Published ≠ Connected ≠ Accepted。Boolean 属于 Discrete Fields，dashboard 用 stripes 展示 |
| `/RealOutputs/Vision/<逻辑名>/TagPoses` | `Pose3d[]`，检测标签在场地布局中的完整位置和朝向 | 逐相机三维识别线；不依赖定位接受，每周期发布，空数组清除旧线 |
| `VisionSystemSim-main/Sim Field` | 仅 SIM，PhotonVision 标准 Field2d，经 NetworkTables 发布 | 机器人真值、本轮曝光相机位姿、apriltag、二维可见目标；估计显示使用 RobotState/Pose/FusedPose |
| CameraServer `sim-<代号>-<相机>-raw` / `-processed` | 仅 SIM：PhotonCameraSim 视频流（默认开） | 模拟相机画面；processed 流叠加标签检测角点/包围框，用 AdvantageScope Camera Streams 查看 |
| `/RealOutputs/Drive/*` | 融合过程诊断：RejectedSamples、AcceptedVision、`Vision/<相机>/Decision`、PoseReset；控制：请求/执行速度、模块目标、ForceX/Y、Request | 融合由底盘完成，相机融合决定在 `Drive/Vision/<camera>/Decision`。`InitialMultiTagSeed` 表示禁用时初始化，`MultiTagReconfirmed` 表示短时缺样后复核，`SingleTagConverged` 和 `MultiTagConverged` 表示持续一致后放行。后面三种只做加权融合。同相机同周期多帧优先保留确认原因。同一曝光只有被选中的相机记录放行原因，其余按实际融合或重置后的历史边界记录 |
| `/RealOutputs/RobotState/Pose/*` | 位姿状态：FusedPose、OdometryOnly、Quality、Healthy、Precise，每周期一条；预测：PredictedPose、PredictionHorizonSeconds、PredictionInputAgeSeconds | `PoseState` 收到 `Drive` 发布的快照时记录状态；预测字段只在调用 `PoseState.predict` 时输出，多点跟随传入 0，将控制反馈对齐到当前时刻。过点和停车仍使用 FusedPose |
| `/RealOutputs/Pathfinding/*`、`Assist/*` | 目标、误差、航向、反馈、结果 | Auto 与 Back 共用[寻路记录](#动态寻路)。对位看 Assist |
| `/RealOutputs/Assist/Stage`、`TargetPose`、`FinalPose` | APPROACH 或 FINAL 时 TargetPose 是当前控制点，FinalPose 是固定终点或当拍追踪目标。LATERAL 使用 TargetPose 定义目标轴 | 只在对应阶段和命令运行中解读，未知联盟为 INACTIVE |
| `/RealOutputs/Assist/OnLine`、`LateralErrorMeters`、`AtGoal`、`Result` | OnLine 允许纵向运动。AtGoal 要求最终点稳定 | 侧向或完整对位分别看本模式的标志。接管为 MANUAL_OVERRIDE，取消为 CANCELLED，定位异常为 FAULT，超时为 TIMEOUT，联盟未知为 UNKNOWN_ALLIANCE |
| `/RealOutputs/Scheduler/Events` | 每周期 JSON 事件数组 | 名称、requirements、初始化/结束/中断者；固定键保留同周期多个事件 |
| `/RealOutputs/Lights/Regions/*` | 来源、效果、进度、像素 | 分区仲裁与覆盖依据 |
| `/RealOutputs/Superstructure/*` | `State`（`IDLE`、`MOVE_UPPER`、`MOVE_LOWER`、`FAULT_LATCHED`） | 上层流程当前状态 |
| `/RealOutputs/RobotState/Health/Issues` | `String[]`，首次、变化及清空时记录 | 按定位、电梯运动故障、相机、遥控手柄排序，最后追加底盘和电梯的[启动限流故障](#启动限流故障)。空数组只表示检查项正常 |
| `/RealOutputs/AlertGroups/Power/errors` | `String[]`，Power 组高优先级告警 | 启动读失败时，正文包含 CAN 总线、设备号和最终错误名 |
| `/RealOutputs/Superstructure/RequestStatus`、`BlockedBy` | 当前请求状态及阻塞原因，变化时记录 | 没有请求时为 IDLE。拒绝记录一拍，随后显示当前项。成功后离开原目标可出现 SUCCESS 和 LEFT_TARGET |
| `/RealOutputs/Elevator/*` | `Goal`、`Position`、`Velocity`、`Volts`、`AtGoal`、`Initialized`、`FaultReason`（`NONE`、`DISCONNECTED`、`RESET_TIMEOUT`、`MOTION_TIMEOUT`） | AtGoal 表示当前进入位置和速度容差，未计算稳定时长。完成依据为本次请求结果 |
| `/RealOutputs/RobotState/RobotComponents` | `Pose3d[]`，恰好 9 项纯 robot-relative 组件位姿（model_0..8） | AdvantageScope 3D 机身+电梯伸缩；base 单独绑 `RobotState/Pose/FusedPose` 作父变换，不进数组、不输出重复字段；REPLAY 同路径重算 |
| `/RealOutputs/RobotState/GroundPieces/Centers` | `Translation2d[]`，地面中心 | 装有道具镜头时按曝光投影。无有效目标时发布空组，曝光时间见 `Vision/Frames/ObjectDetections` |
| `/RealOutputs/RobotState/GamePieces/<key>` | `Pose3d[]`，车载道具的场地位姿 | 同 key 多来源拼接，全空时发空数组清残影。默认未注册。见[道具显示](../../dashboards/advantagescope/README.md#道具可视化gamepieces-字段) |

## 如何判断是这次动作

1. 确认工作区、命令和本次源日志。按 `/DriverStation/Enabled` 上升沿到下降沿切段，再保留禁用后到下次启动前的退出记录。按日志时间报告秒数，避免混用墙上时刻。[无人值守场景](../guidance/acceptance.md)还要核对输入会话和原始日志的 SIM 身份。
2. 日志按变化写入，读每周期要保留上次取值。缺少字段不能补成成功条件。禁用预览切换时，上一趟的 SUCCESS 可能仍在。要找本次命令的 INITIALIZE、启动值、目标变化与实测运动，再判 FINISH 或 INTERRUPT。若当拍直接拒绝，记录实际原因和停车状态。
3. 手柄看 `/Driver/Connected` 与对应轴、按键的真实边沿。电梯需看本次新请求，单帧 AtGoal 可能来自旧目标。区分回中、断开和禁用。低频 NT 适合看进度，瞬时事件读源文件。解析同周期全部事件 JSON，比较事件字段、顺序和时间，不按对象键排列判差异。

## 回放与数据边界

回放只支持同版程序产生的日志。走 AdvantageKit 原生 REPLAY 模式，输出在 `/ReplayOutputs/`。WPILOGReader 跳过旧 ReplayOutputs。回放只恢复传感器和驾驶站等输入，不装配 MuJoCo。分析碰撞、轮载或飞坡时用 AdvantageScope 打开本次 SIM 原始日志。实际位置来自桌面设备层写出的 Simulation，接入或断开 AdvantageScope 不影响控制。

比对时先核源文件和回放文件的 `/Timestamp` 首尾。当前原生读端到文件末尾时会停止，回放可能少最后一拍。用源文件确认运行结束、停车和退出事件都已落在共同时间段内。若关键事件只出现在未覆盖的尾部，不能据回放判定通过。

日志不保存或恢复模块配置 JSON，不维护参数或轨迹哈希。标定版本是诊断元数据；重算使用当前代码和配置，设备输入仍以 `Logger.processInputs` 恢复的数据为准。

`cameraIndex` 指向同一批的 Cameras。按逻辑名对照相机，不能假设不同配置或模式下数组下标相同。PhotonVision 的 `publishTime` 是发布时刻，Limelight 的是本地接收时刻，后者的 `timeSyncAge` 用 −1 表示未知。融合一律用 `captureTime`。无解时保留时刻和状态，`headingSource=NONE`，零占位位姿不参与融合。

视觉回放和查询只支持当前输入格式。`/Vision/Frames/Measurements` 为空数组表示本周期没有新标签帧。缺少此字段的日志不能用于重算视觉定位。检查航向来源可用 `wpilog_query.py stats 日志 --field '/Vision/Frames/Measurements[0].solution.headingSource'`，其中 `[0]` 是这批的第一帧，具体相机看 `cameraIndex`。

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

## 比赛场次与构建版本

[按场次查询](../guidance/workspace-setup.md#按场次找比赛日志)只列 `FMSAttached=true`、类型和场号有效的区间，排除标为 SIM、REPLAY 或带回放字段的副本。以日志内部值为准。

- **哪台车、哪一场**　先对 `SystemStats/TeamNumber` 和 `RealMetadata/RobotMode`。12429 对应 COMBAT_B，6766 对应 COMBAT_A，未知队号也可能落到 A。再核对 FMS 的 `EventName` 原文、联盟站位和现场记录。赛事代码与 FMS 赛名可能不同。`MatchType` 的 1、2、3 分别为练习 P、资格 Q、淘汰 E。Q12 对应 2 和 `MatchNumber=12`。`ReplayNumber=0` 是原赛，正数是场上重赛，和离线 REPLAY 分开。
- **哪一段**　查询按状态变化切段。`Enabled` 表示是否使能，`Mode` 来自 `DriverStation/RobotMode`。同一场可能有多个使能段或跨文件重启。起止秒取自该文件的记录时间，截止于下一次变化或文件末尾。核对 `DSAttached`、`OpMode` 和调度事件。跨文件比较先看 `EpochTimeValid`，只用有效的 `EpochTime` 对照现场时间。文件顺序、启动后秒数和倒计时 `MatchTime` 都不能单独判断哪场更晚。
- **什么版本**　[Robot.recordMetadata](../../src/main/java/frc/robot/Robot.java) 在 Logger 启动前记录 GVersion 结果。读源文件的 `RealMetadata/GitSHA` 完整值，用 `git show --no-patch <SHA>` 对照[比赛快照](../guidance/git-workflow.md#比赛分支与部署快照)。`BuildDate` 是编译时间，`GitDate` 是提交时间，选场另查 `/Field/World`。回放的 `ReplayMetadata/GitSHA` 只指重算代码。
- **何时不能确定**　`GitDirty` 为 `Uncommitted changes`、`Unknown` 或版本字段缺失时，只报告能读出的基线和缺口。GVersion 1.10 的 `All changes committed` 只说明没检测到未暂存差异，比赛部署流程另查暂存和未跟踪文件。普通构建还要核对现场改动。缺少本地提交时保留日志 SHA 并注明源码待核，不能拿当前 HEAD、标定版或分支名补全。

## 机构请求与反馈

[容器](../../src/main/java/frc/robot/RobotContainer.java)在调度前读输入，调度后发布上层请求状态。先按[本次动作](#如何判断是这次动作)核对事件和时段。不同机构按各自实现找对应证据，不预设有相同字段。

| 现有电梯证据 | 如何解释 |
| --- | --- |
| `/Driver/DpadUp`、`DpadDown`，`/RealOutputs/Superstructure/State`、`RequestStatus`、`BlockedBy` | 遥控看连接、使能和新按键。自动从调用方找请求。拒绝可能只显示一拍，待处理项可暂时代替当前项显示。日志没有逐请求唯一编号，快速替换或证据不足时注明无法归属 |
| `/Elevator/Inputs/Connected`、`Initialized`、`ResetTimedOut`、`PositionMeters`、`VelocityMps` | 核对当次复位、连接和故障。位置 m，速度 m/s。`/RealOutputs/Elevator/Position`、`Velocity` 和组件画面来自传感器反馈 |
| `/RealOutputs/Simulation/Elevator/Position`、`Velocity` | 仅 SIM 源日志。物理批次结束时 ElevatorSim 的高度（m）和速度（m/s），不含转子零位偏置。对照同拍目标与反馈检查标定。旧版这两个键重复反馈，不能作独立证据。实车需外测，回放不重算真值 |
| `/Elevator/Inputs/AppliedVolts`、`FollowerVolts`、`StatorCurrentAmps`、`FollowerStatorCurrentAmps` | 主从实际读回的电压 V 与定子电流 A，按安装和跟随方向解释。结合供电有效性、`LimitStatus` 和 `LimitConfirmedAmps`。限流目标不代表已应用或已经触发限流 |
| `/RealOutputs/Elevator/Goal`、`AtGoal`、`FaultReason` | 读取输入时记录当时的目标（m），没有设备内部逐点规划曲线。切换动作当拍可能仍指向旧目标。`AtGoal` 没有检查稳定时间，也不能单独证明复位完成 |

先确认新目标，再按[机构实现](../../src/main/java/frc/robot/subsystems/elevator/Elevator.java)和对应配置找位置与速度同时满足条件的区间。以该次请求的成功记录核实稳定完成，不能只拿两条变化记录逆推去抖器。回到 IDLE 后保持目标可能重新锁定。`SUCCESS` 与 `LEFT_TARGET` 可同时出现，[当前就绪](../../src/main/java/frc/robot/superstructure/Superstructure.java#L101)还要核对原目标、动作是否仍有效和阻塞原因。没有独立 `ready()` 日志。下一动作是否执行还要看调用方和输出。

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

- 查 `/RealOutputs/Drive/Request`。Velocity 为普通驾驶，`RequestedVelocity` 为请求，`CommandedVelocity` 为限速并离散化后的输出。Setpoint 为原生自动命令，`CommandedVelocity`、`ModuleTargets` 和 `ForceXNewtons`、`ForceYNewtons` 来自库。Idle 和 Brake 时忽略上次值。Phoenix 设备反馈查 `/Drive/State/ModuleTargets`、`ModuleVelocities`、`ModulePositions`。
- [DriveIOPhoenix](../../src/main/java/frc/robot/subsystems/drive/DriveIOPhoenix.java) 为电压和定子电流申请 50 Hz，另有总线优化。实际刷新需核实。`DriveVolts` 与 `SteerVolts` 为每周期读到的四轮缓存值，没有逐电压信号时间戳。原始转数按下方批次记录。不能把每个高频点当作一次独立电压采样，也不能从写盘次数推出设备频率。请求在调度中发出，反馈在调度前读取。时间偏移足以改变结论时只报告限制。

### 分轴反馈

`RealMetadata/DriveControl` 记录行走和转向的电压闭环配置。`/Drive/State` 中下列数据按行走四台、转向四台排列，每组依次为 FL、FR、BL、BR。

| 字段 | 如何判读 |
| --- | --- |
| DeviceReset | 运行中检测到设备复位。当前实际输出看 ControlMode。调车前需另核对启动配置和厂商报错，详见[底盘装配](../guidance/ctre-integration.md#3-模式与资源) |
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
| 控制到点 vs 真值误差 | `Pathfinding/GoalPose`、`RobotState/Pose/FusedPose`、`Simulation/GroundTruth` |
| 自动生命周期与中断 | `Scheduler/Events`、`Scheduler/Command`、`Scheduler/Event`、`Scheduler/Interruptor` |
| 自动结果与阶段 | `Pathfinding/Result`、`Pathfinding/Stage`、`Pathfinding/Reason`、`Pathfinding/Name` |
| 设备执行与请求 | `Drive/Request`、`Drive/State`、`RealOutputs/Drive/*` |
| 实车日志匹配运行 | 先查[比赛场次与构建版本](#比赛场次与构建版本)，再对 `RealMetadata/DriveCalibrationVersion`、`Pathfinding/Name`、`Scheduler/Events` |

## 自动结果与驾驶摘要

`Pathfinding/GoalPose` 是任务请求的终点，`ResolvedGoal` 是单点导航结束时的落点，`Waypoints` 是任务请求点列。动态单点只在寻路时更新有效请求。首拍无有效目标时点列为空，`Reason` 为 `NOT_STARTED`。运行中来源明确撤回目标会得到 `INTERRUPTED`。进入 `SETTLING` 后按本次 `ResolvedGoal` 确认停稳。先从[场地与目标](../../src/main/deploy/README.md)核对请求，再从真值或外部测量检查实际到达。只看选中的终点和车上估计会漏掉选错场地、落点偏移或定位误差。

驾驶端可按 5 Hz 只取两个 NT 最新值。订阅 `/AdvantageKit/RealOutputs/RobotState/Health/Issues` 和 `/AdvantageKit/RealOutputs/Superstructure/BlockedBy`，调试再展开模块原始输入。复位中属于等待，空视觉帧不代表相机掉线。瞬态故障回看本地日志。其他客户端全量订阅时，总流量仍会增加。

### 动态寻路

用 `DriverStation/OpMode`、启动沿和 `Scheduler/Events` 定位本趟。单点 Auto 与 Back 看 `PathfindToPose`，预设点列看 `FollowPath`，三桩看 `PathfindThenFollowPath`。直接对位看 `DirectDriveToPose` 和 `Assist/AtGoal`，沿线驾驶看 `DirectDriveAlongLine` 和 `Assist/OnLine`。沿线仍允许纵向移动。

**Auto 没出发时**，先找本次命令的 `Pathfinding/Reason`。见到 `MAP_UNAVAILABLE` 查 MapError，`INVALID_GOAL` 查目标或必经点，`START_BLOCKED` 查起点和障碍，`START_MOVING` 查起步速度，`INVALID_GAINS` 查两项增益。`NOT_PERMITTED` 表示驾驶许可未通过，对照同拍的精定位、联盟、FMS 和急停状态。

开启地面球镜头后，在 `PracticeCycle/Stage=TRACK` 对齐 `Vision/Frames/ObjectDetections`、`RobotState/GroundPieces/Centers` 和 `Assist/TargetPose`。仿真侧 `Simulation/Optics/FuelAtExposure` 只用于比对。没有初选球记 `NO_TARGET`，追踪中断或等待超时记 `TRACK_FAILED`，交接复核失效记 `TARGET_LOST`。

正常交接时，OpMode 主动取消已到位的保持命令。此时 `Assist/Result=CANCELLED`，同拍 `Drive/Request=Idle` 且 `PracticeCycle/Stage=UPPER`。追踪中丢球时 `Assist/Result=TARGET_LOST`，驱动同样转为 `Idle`，机构保持空闲。整轮是否成功看 `PracticeCycle/Result`。

升降练习先看 `PracticeCycle/Result`。导航前的 `NOT_PERMITTED` 表示练习条件不满足，需训练场、联盟已知、无 FMS 且未急停。机构不可用时直接记录根图或电梯的阻塞原因。只有尝试导航后失败才记 `NAVIGATION_FAILED`。

| 前缀 | 字段 | 如何判断 |
| --- | --- | --- |
| `/Pathfinding/Map/` | Json、ReadError、Matched | 开局读到的原图、读取错误和与随包原图比对的结果。回放用此输入和 `/Field/` 重新加载 |
| `/TunableInputs/` | .tuneSeq、.tunedPaths、Pathfinding/KpXy、Pathfinding/KpHeading | AdvantageKit 只记录发生的调整。未调整时沿用程序默认值。写 NT 用 [Tunables](../guidance/tuning.md#三桩在线调参) |
| `/RealOutputs/Pathfinding/` | KpXy、KpHeading | 本趟启动读取的增益，预览不重读。方向 P 用于原生跟随器的朝向反馈 |
| 同上 | MapFile、MapReady、MapError | 部署图路径和启动时地图检查。回放不查本机部署路径 |
| 同上 | Name、Stage | 任务和阶段。入口看驾驶站模式和 `Driver/Pathfind`。PREVIEW 和 INACTIVE 为预览与清除。FOLLOWING 跟随，SETTLING 等待稳定，EXIT 退出 |
| 同上 | GoalPose、ResolvedGoal | 场心坐标，位置 m、朝向 rad。GoalPose 是请求终点。单点原生运动到达后发布本次落点，其他情况为空数组 |
| 同上 | Waypoints | 请求点列，单点只有一个位置。原生交接不等于实车经过，用真值、朝向和速度按顺序核对 |
| 同上 | DynamicObstacles | 调度前向全场栅格提交的车心禁行框，`Translation2d[]` 按每框最小角、最大角排列，空快照撤销动态占用。是否正在执行命令不改变它 |
| 同上 | Result、Reason | 导航结果与原因。SUCCESS / SETTLED 表示到达本次落点。推杆接管为 MANUAL_OVERRIDE，松开或禁用可能由调度器取消。TIMEOUT 与 FAULT 需查超时、定位、禁行或无路原因 |
| `/RealOutputs/PracticeCycle/` | Stage、Ready、Result | 依次看复位、导航、可选的 TRACK、上升、下降和完成。Ready 是最近一次确认的动作。与工位误差、`Superstructure/RequestStatus`、`BlockedBy` 和 `Elevator/Position` 对齐 |

首拍延迟从调度 INITIALIZE 到首次 `Drive/Request=Setpoint`。运行预算看 `LoggedOpModeRobot/FullCycleMS`。按 `Timestamp` 对齐控制输出和事件，WPILOG 记录时间戳用纳秒，读成秒后与相机曝光和控制时钟比较。启动点从实测取，不重置机器人。单点请求落在禁区时可停到附近，不能由此认定已到得分工位。

同版回放重新搜索、跟随与判断。对比同一时间的目标、落点、停车、动作和四轮输出，调度事件按 JSON 解析后逐项比。控制台、耗时、SIM 真值和接收器诊断单列。详见[验收](../guidance/acceptance.md)。

### 启动限流故障

在 AdvantageScope 打开 `/RealOutputs/RobotState/Health/Issues`。每台读不到原限流配置的电机占一项，顺序与机构的 `LimitStatus` 数组一致。

| 故障码示例 | 含义 | 对应原始输入 |
| --- | --- | --- |
| `DRIVE_LIMIT_READ_FAILED/FL_STEER/RxTimeout` | 左前转向读取超时 | `/Drive/State/LimitStatus` 先行走（DRIVE）后转向（STEER），两组均按 FL、FR、BL、BR 排列 |
| `ELEVATOR_LIMIT_READ_FAILED/FOLLOWER/ConfigFailed` | 电梯从机读配置失败 | `/Elevator/Inputs/LimitStatus` 先主机（LEADER）后从机（FOLLOWER） |

只有 `BASELINE_` 开头的状态会生成这类故障码。单独的 `RxTimeout` 表示运行中写入超时，不能据此判定启动失败。

查 `/RealOutputs/AlertGroups/Power/errors` 定位总线和设备号。该电机继续使用设备原配置，换档、禁用或重连都不会恢复动态限流。排查设备与 CAN 连接后，重新启动机器人程序，确认读回成功并检查 `LimitConfirmedAmps`。回放时在 `/ReplayOutputs/RobotState/Health/Issues` 查看重算结果。回放不创建设备，设备告警看原日志的 `RealOutputs`。
