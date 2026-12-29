# 日志契约

核心输入每周期完整记录。显示降频可以减少仪表盘负担，不能裁掉高频批次、相机帧或身份字段。

| 路径 | 数据/单位 | 用途 |
| --- | --- | --- |
| `/RealMetadata/RobotMode`、DriveCalibrationVersion | 运行模式 / 标定版本 | 诊断当前身份，不用于回放重建；回放日志保留并新增 `/ReplayMetadata/` |
| `/DriverStation/*` | DSAttached、AllianceStation、RobotMode、OpMode、Enabled | 驾驶站连接、站位、模式、具体选项和启动状态。与元数据的 SIM / 实车身份分开 |
| `/Driver` | 摇杆、按钮、连接，含 `LateralAlign`、`Pathfind` | Back 有可用地图时参与辅助仲裁。没有对位目标时仍记录左右面键，驾驶仲裁忽略这两个输入。联盟不在 IO 边界记录，由框架 `DriverStation/AllianceStation` 记录与回放 |
| `/Power/Inputs` | Connected、VoltageVolts、ControllerVolts、TotalCurrentAmps | PDP 总电流只作对照。PDP 断连或电压无效时改用主控电压。两路均失效当拍进入 CRITICAL。`MissingInputs` 表示逐台电机取电数据不全 |
| `/Drive/State`、`/Elevator/Inputs`、`/Arm/Inputs`、`/Intake/Inputs` | SupplyCurrentAmps、SupplyAgeSeconds、SupplyValid、SupplyStatus | 带符号原值。前四行走、后四转向，组内 FL/FR/BL/BR，电梯主、从。SubZero 的臂按枢轴、辊，intake 按翻转、送料、居中。原 DriveCurrentAmps、SteerCurrentAmps、StatorCurrentAmps、FollowerStatorCurrentAmps 仍为定子电流 |
| 同上 | LimitTargetAmps、LimitConfirmedAmps、LimitGeneration、LimitDurationMs、LimitStatus | 下一次输入采样记录单机目标、最后确认、目标代次、上次调用耗时和结果。NaN 未知，正无穷表示原上限未启用。`BASELINE` 表示启动读回成功，`BASELINE_<CTRE 返回名>` 表示最终读失败，`OK` 表示厂商写入成功。同一目标重试不增加代次，耗时只表示上一次调用，不能由代次推算尝试次数。回放只恢复诊断 |
| `/Robot/Variant` | Schema、Id | 桌面开局记录。版本 1，默认 `combat-a`，显式新车 `subzero-2025`。后者同时需要 2025 Welded。REPLAY 从源读回，不接收车型覆盖 |
| `/Arm/Inputs`、`/Intake/Inputs` | PositionRad、VelocityRadS、Connected、RollerAngleRad、供电读数 | 仅 SubZero。臂另记 EncoderRotations、Initialized、RollerStatorCurrentAmps。intake 另记 CenteringAngleRad、Linebreak，低电平挡光。持料不能从单帧高电流推断 |
| `/Field/World`、`/Field/LayoutId`、`/Field/Definition` | 开局记录场地、版型和 WPILib Field JSON 原文 | 同版回放从原文恢复尺寸与标签，策略坐标随程序。旧版属性文本日志需用对应旧程序回放 |
| `/RealOutputs/Simulation/Run/*` | Engine、Version、World、Vehicle、ModelRevision、Start、Input、Exercise、Condition、Seed、Battery | 启动时本次模型与初态。单点用 PATHFIND，三桩和重启用 THREE_POST。Start 是摆车位置，之后 DS 换路线、定位重置均不改变车身位置。只在 SIM 写出 |
| 同上 | WheelGrip、WheelWearMm、FrameClearanceMm、Tire、SteerDragNm、SteerInertia、Underbody、DevicePeriod、StepSeconds | 全场抓地倍率、半径减少量和新轮梁高 mm、轮胎与转向参数、车底估算、设备周期和物理步长 s。机器人继续读本车的标称配置 |
| `/RealOutputs/Simulation/Physics/*` | Time、DeviceTime、AgeSeconds、Steps、PendingSeconds、DroppedSeconds、Overflow | 物理秒、最新设备回调时间 s、快照年龄 s、本批子步数、不足一步的余量 s、累计丢时 s 和溢出计数。对照传感器用 DeviceTime，对照接触用 Time，避免混用两种时钟 |
| 同上 | TimingMs、BatchMs、SolveMs、NativeMs | 快照间最大的回调间隔、设备读取、求解、回填耗时 ms。逐次回调的批耗时、求解和原生调用耗时分别存成数组，计算分位数时展开数组 |
| 同上 | DriveTorqueNm、SteerTorqueNm、Azimuth、SteerRate | 传给物理模型的轮轴与转舵转矩 N·m、物理舵角 rad、舵角速度 rad/s。与 Drive/State 中设备端原始读数分开 |
| `/RealOutputs/Simulation/Physics/*` | MassKg、Inertia、WheelInertia、Radius、Friction、WheelAngle | 模型质量 kg，初始姿态绕车身原点 Z 轴的惯量及轮轴惯量 kg·m²。运动后不应把 Inertia 当作当前姿态的惯量，物理半径 m，轮胎实际摩擦系数，连续轮角 rad。轮序 FL、FR、BL、BR |
| `/RealOutputs/Simulation/Physics/*` | WheelSpeed、Slip、LateralSlip、NormalNewtons、GripLimitNewtons、GripUsage | 轮轴 rad/s、接地点纵横滑速 m/s、末步轮载与牵引上限 N、牵引占比。接近 1 时一起看车体速度与轮速 |
| `/RealOutputs/Simulation/GroundTruth3d` | Pose3d | 机身原点。平面投影为 `GroundTruth`。`TrueVelocity` 为原点的机体系平面速度。转动时原点与质心速度可不同 |
| `/RealOutputs/Simulation/Physics/*` | MassCenter、MassCenterVelocity、VerticalSpeed、GroundedMask、RunValid、FirstFault | 场地系质心坐标 m、速度 m/s、竖直速度 m/s。轮胎支撑从低位到高位为 FL、FR、BL、BR。全零也可能由车架承重。任一车辆越过模型限制就记录首错 |
| `/RealOutputs/Simulation/Physics/*` | BodyParts、BodyGap、BodySupportNewtons、BodyOutline0–12、BodyAxles3d | 部件名、各部件的最小有符号间隙 m、向上支撑 N、各部件底面闭合折线和四个轮轴中心。前三项按同一部件序号，折线和轮轴用场地坐标 m |
| `/RealOutputs/Simulation/Physics/*` | BodyContacts3d、BodyContactParts、BodyContactTimes、BodyContactNormals、BodyContactImpulses、BodyContactFaces | 本批逐触点的位置、部件序号、物理子步时刻、单位法向、法向冲量 N·s、接触面位掩码。地面 1、坡口 2、斜面 4、脊顶 8、侧壁 16。与水平碰撞分开 |
| `/RealOutputs/Simulation/Physics/Step*` | Times、Poses3d、Center、CenterVelocity、VerticalSpeed、GroundedMask、BodyGap、BodyImpulse、BodySupport、BodyPart | 仅 `arena-ramp` 与 `subzero-load`。每批 `Steps` 项，逐步时刻、机身、质心位置与速度、支撑位。车底取全部部件最小间隙 m、合计法向和向上冲量 N·s、主要承重部件（无承重为 −1） |
| `/RealOutputs/Simulation/Physics/Step*` | Gap、NormalImpulse、TractionImpulse、WheelFaces、WheelAngle、WheelSpeed | 同批各 `4 × Steps` 项。先按时刻再按轮序。每轮最小间隙 m、法向与切向合量 N·s、承重面位掩码、连续轮角 rad 和轮速 rad/s。零步时不用上一批数据 |
| `/RealOutputs/Simulation/Mechanisms/*` | StageMeters、CarriageMeters、ArmRad、IntakeRad、RollerRad、Components | SubZero 物理真值。一级和滑架均相对底座。三辊依次为臂辊、送料、居中。九组件与同批 GroundTruth3d 配对 |
| 同上 | LiftForceNewtons、ArmTorqueNm、IntakeTorqueNm、ContactPairs、ContactSeconds、ContactImpulses | 主动滑轨广义力 N，枢轴转矩 N·m。按子步列出机构接触对、时刻 s 和冲量 N·s。地面支撑另看 Physics，不把同车接触记成外部碰撞 |
| `/RealOutputs/Simulation/Arena/*` | Boundary、Solid0–23、Mark0–11、RampOutline、Tags、TagIds、Bumper、ContactCount、ContactMarker、ContactTime、ContactPair、ContactPhase、ContactImpulse、ContactPoint | 蓝方坐标。标签姿态与 ID 一一对应。Solid 是固定碰撞轮廓，Mark 只作标记，RampOutline 为直坡三维剖面和脊线。ContactCount 累计接触开始（BEGIN）次数；接触时间为物理子步 s，法向冲量为 N·s。物理输出只看源日志 |
| `/RealOutputs/Simulation/ImpactCar/*` | Pose、Pose3d、Bumper | 定时碰撞测试车的位姿和保险杠闭合框。单车运行时三项为空数组，不记录该车其余字段 |
| `/RealOutputs/Simulation/ImpactCar/*` | ElapsedSeconds、Request、Speed、AccelerationRequest、TorqueNm、Grip | 本次启动后的物理时间（每 0.1 s 更新，停用为 −1）、场地坐标请求速度和实际速率（m/s）、请求加速度（m/s²）、单轮转矩和最大轮胎牵引占比。接触看 Arena/ContactPair |
| `/RealOutputs/Simulation/ImpactCar/*` | MassKg、Radius、Friction、Volts、Amps、AmpHours | 质量 kg、轮半径 m、摩擦系数、独立电池电压和电流、已用容量 Ah |
| `/RealOutputs/Simulation/Optics/<相机>/*` | Actual、Nominal、CameraPose3d、ProjectedAt、ReportedAt、Sequence、Hidden、TargetCount、LatencyMs、LatencyStdDevMs、XYBaseMeters、XYFloorMeters | PhotonVision 的实装与标定外参分开，实际机位对应投影时刻。投影查历史和帧上报的曝光时刻均以 s 计。按相机与序号对照原帧及融合结果，不能用看见的目标数推断里程计接纳 |
| `/RealOutputs/Simulation/Battery/*` | Time、Duration、WrittenAt、RawVolts、BusVolts、BeforeVolts、TotalAmps、AmpHours、WattHours、Charge、SlowDropVolts | Time 是末次设备结算时间，WrittenAt 是主线程写入配电和主控后的时刻。Charge 和 SlowDropVolts 仅 AGM 有 |
| 同上 | SampleTimes、SampleAmps、SampleBeforeVolts、SampleVolts | 按设备结算顺序保留每次的时刻 s、负载 A、切换前后电压 V。用上一笔电流及前后端电压积分至下一次换载。主循环中可能结算多次 |
| `/RealOutputs/Simulation/Battery/*` | Devices、SignedAmps、DrawnAmps、DeliveredVolts、DeliveredAt、DeviceAh、DeviceWh、Fresh、AgeSeconds、Valid、RunValid | 4 行走、4 转向、2 电梯、可选的 2 臂与 3 intake、常驻负载，顺序以 Devices 为准，单位 A、V、s。厂家仿真接受供电后记值，负流不抵扣。Fresh 失效保留上次有效负载。Valid 为本周期有效，RunValid 在每次启动后遇到无效读数、电压裁剪或超出模型范围即为假，直到下次启动。另查物理丢时与溢出 |
| `/RealOutputs/RobotState/Power/*` | Intent、Profile、Reason、VoltageVolts、SupplyCurrentAmps、ValidMotors、MotorCount、MissingInputs | 动作 NORMAL / ELEVATOR_UP，保护 CONSERVE / CRITICAL 优先。合计仅含有效正向取电，缺测时只报部分和。回放比较 `/ReplayOutputs/` 下同名字段 |
| `/RealOutputs/Drive/Power/*`、`/RealOutputs/Elevator/Power/*` | DriveAmps、SteerAmps、SupplyAmps 和 DriveCapAmps、SteerCapAmps、CapAmps | 分组取电合计与本周期各台候选上限。Cap 为 0 表示恢复原配置。实际确认看各台 LimitConfirmedAmps |
| `/Driver/*`、`/RealOutputs/Driver/ForwardDirection` | Forward、Left、Turn、ResetForward、RobotRelative、Pathfind 与驾驶前方 | 左杆前推 Forward 为正，右推 Left 为负。Start 只记录。默认车 LB 只记录，Back 写 Pathfind。SubZero 的 LB 为 Slow，Back 仅换侧，LT、RT、RB、A、B、X、Y 及方向键由控制层解释。蓝方 0、红方 π rad，未知时只取零偏角。回放核对输入、方向和调度 |
| `/Drive/State` | 轮组、原始陀螺仪、采样数组、DAQ、电压/电流、5 Hz CAN 利用率和错误计数 | 不再依赖 Phoenix 已融合位姿重建定位；SIM 的 CAN 状态为 Unavailable |
| `/Vision/Frames/Measurements` | 按 IO 读取顺序记录的 `AprilTagFrame[]`，每帧 144 字节 | 相机索引、帧号、曝光、发布或接收时刻、同步年龄。`solution` 含三维整车位姿、参与标签数、距离、歧义、解算状态和航向来源。`noise` 保存本机的平移和航向误差系数与下限 |
| `/Vision/Frames/Methods` | 与 Measurements 一一对应的 `String[]` | 仅诊断[求解方法](../../src/main/java/frc/robot/subsystems/vision/AGENTS.md#求解约定)。例如两台相机都用 `MEGATAG1` 时，仍要看各帧的 `solution.headingSource` 才能区分普通单标签、优质单标签和多标签 |
| `/Vision/Frames` 下的相机状态 | Cameras、Connected、TagIds、TagCameraIndices、DroppedFrames | 逻辑名、对应的在线状态、最新可见标签及其相机索引、各路累计可观察掉帧数之和 |
| `/RealOutputs/Vision/<逻辑名>/Connected` | `Boolean`，逐相机逐周期 | 真实连接状态；Published ≠ Connected ≠ Accepted。Boolean 属于 Discrete Fields，dashboard 用 stripes 展示 |
| `/RealOutputs/Vision/<逻辑名>/TagPoses` | `Pose3d[]`，检测标签在场地布局中的完整位置和朝向 | 逐相机三维识别线；不依赖定位接受，每周期发布，空数组清除旧线 |
| `VisionSystemSim-main/Sim Field` | 仅 SIM，PhotonVision 标准 Field2d，经 NetworkTables 发布 | 机器人真值、本轮曝光相机位姿、apriltag、二维可见目标；估计显示使用 RobotState/Pose/FusedPose |
| CameraServer `sim-<代号>-<相机>-raw` / `-processed` | 仅 SIM：PhotonCameraSim 视频流（默认开） | 模拟相机画面；processed 流叠加标签检测角点/包围框，用 AdvantageScope Camera Streams 查看 |
| `/RealOutputs/Drive/*` | 融合过程诊断：RejectedSamples、AcceptedVision、`Vision/<相机>/Decision`、PoseReset；控制：请求/执行速度、模块目标、ForceX/Y、Request | 融合由底盘完成，相机融合决定在 `Drive/Vision/<camera>/Decision`。`InitialMultiTagSeed` 表示禁用时初始化，`MultiTagReconfirmed` 表示短时缺样后复核，`SingleTagConverged` 和 `MultiTagConverged` 表示持续一致后放行。后面三种只做加权融合。同相机同周期多帧优先保留确认原因。同一曝光只有被选中的相机记录放行原因，其余按实际融合或重置后的历史边界记录 |
| `/RealOutputs/RobotState/Pose/*` | 位姿状态：FusedPose、OdometryOnly、Quality、Healthy、Precise，每周期一条；预测：PredictedPose、PredictionHorizonSeconds、PredictionInputAgeSeconds | `PoseState` 收到 `Drive` 发布的快照时记录状态；预测字段只在调用 `PoseState.predict` 时输出，目前没有生产调用方 |
| `/RealOutputs/Pathfinding/*`、`Assist/*` | 目标、误差、航向、反馈、结果 | Auto 与 Back 共用[寻路记录](#动态寻路)。对位看 Assist |
| `/RealOutputs/Assist/Stage`、`TargetPose`、`FinalPose` | APPROACH 或 FINAL 时 TargetPose 是当前控制点，FinalPose 是冻结的终点。LATERAL 使用 TargetPose 定义目标轴 | 只在对应阶段和命令运行中解读，未知联盟为 INACTIVE |
| `/RealOutputs/Assist/OnLine`、`LateralErrorMeters`、`AtGoal`、`Result` | OnLine 允许纵向运动。AtGoal 要求最终点稳定 | 侧向或完整对位分别看本模式的标志。接管为 MANUAL_OVERRIDE，取消为 CANCELLED，定位异常为 FAULT，超时为 TIMEOUT，联盟未知为 UNKNOWN_ALLIANCE |
| `/RealOutputs/Scheduler/Events` | 每周期 JSON 事件数组 | 名称、requirements、初始化/结束/中断者；固定键保留同周期多个事件 |
| `/RealOutputs/Lights/Regions/*` | 来源、效果、进度、像素 | 分区仲裁与覆盖依据 |
| `/RealOutputs/Superstructure/*` | `State`（`IDLE`、`MOVE_UPPER`、`MOVE_LOWER`、`FAULT_LATCHED`） | 上层流程当前状态 |
| `/RealOutputs/RobotState/Health/Issues` | `String[]`，首次、变化及清空时记录 | 按定位、电梯运动故障、相机、遥控手柄排序，最后追加机构故障及各机构的[启动限流故障](#启动限流故障)。空数组只表示检查项正常 |
| `/RealOutputs/AlertGroups/Power/errors` | `String[]`，Power 组高优先级告警 | 启动读失败时，正文包含 CAN 总线、设备号和最终错误名 |
| `/RealOutputs/Superstructure/RequestStatus`、`BlockedBy` | 当前请求状态及阻塞原因，变化时记录 | 没有请求时为 IDLE。拒绝记录一拍，随后显示当前项。成功后离开原目标可出现 SUCCESS 和 LEFT_TARGET |
| `/RealOutputs/Elevator/*` | `Goal`、`Position`、`Velocity`、`Volts`、`AtGoal`、`Initialized`、`FaultReason`（`NONE`、`DISCONNECTED`、`RESET_TIMEOUT`、`MOTION_TIMEOUT`） | AtGoal 表示当前进入位置和速度容差，未计算稳定时长。完成依据为本次请求结果 |
| `/RealOutputs/RobotState/RobotComponents` | `Pose3d[]`，可用时 9 项车身局部组件位姿（model_0..8）。SubZero 未就绪或掉线时为空，ComponentsAvailable 为假 | AdvantageScope 3D 机身+电梯伸缩；base 单独绑 `RobotState/Pose/FusedPose` 作父变换，不进数组、不输出重复字段；REPLAY 同路径重算 |
| `/RealOutputs/RobotState/GamePieces/<key>` | `Pose3d[]`，场地坐标下的道具位姿 | 同 key 多来源拼接，全空时发空数组清残影。默认车没有道具来源。SubZero 按持料归属发布 Coral 和 Algae。REPLAY 从恢复的输入重算。见[道具显示](../../dashboards/advantagescope/README.md#道具可视化gamepieces-字段) |

## 如何判断是这次动作

1. 确认工作区、命令和本次源日志。按 `/DriverStation/Enabled` 上升沿到下降沿切段，再保留禁用后到下次启动前的退出记录。按日志时间报告秒数，避免混用墙上时刻。[无人值守场景](../guidance/acceptance.md)还要核对输入会话和原始日志的 SIM 身份。
2. 日志按变化写入，读每周期要保留上次取值。缺少字段不能补成成功条件。禁用预览切换时，上一趟的 SUCCESS 可能仍在。要找本次命令的 INITIALIZE、启动值、目标变化与实测运动，再判 FINISH 或 INTERRUPT。若当拍直接拒绝，记录实际原因和停车状态。
3. 手柄看 `/Driver/Connected` 与对应轴、按键的真实边沿。电梯需看本次新请求，单帧 AtGoal 可能来自旧目标。区分回中、断开和禁用。低频 NT 适合看进度，瞬时事件读源文件。解析同周期全部事件 JSON，比较事件字段、顺序和时间，不按对象键排列判差异。

## 回放与数据边界

回放只支持同版程序产生的日志。走 AdvantageKit 原生 REPLAY 模式，输出在 `/ReplayOutputs/`。WPILOGReader 跳过旧 ReplayOutputs。回放只恢复传感器和驾驶站等输入，不装配 MuJoCo。分析碰撞、轮载或飞坡时用 AdvantageScope 打开本次 SIM 原始日志。实际位置来自桌面设备层写出的 Simulation，接入或断开 AdvantageScope 不影响控制。

同版回放先恢复 `Field`，再从 `Robot/Variant` 读取车型，装配时从 `Pathfinding/Map` 恢复寻路图。缺少车型键时仅沿用默认装配，不能用默认车解释旧三机构日志。地图无效时核对 `MapReady` 与 `MapError`。缺少场地定义、地图或三机构身份的历史日志请在记录时的版本回放。

比对时先核源文件和回放文件的 `/Timestamp` 首尾。当前原生读端到文件末尾时会停止，回放可能少最后一拍。用源文件确认运行结束、停车和退出事件都已落在共同时间段内。若关键事件只出现在未覆盖的尾部，不能据回放判定通过。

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

先确认新目标，再按[机构实现](../../src/main/java/frc/robot/subsystems/elevator/Elevator.java)和对应配置找位置与速度同时满足条件的区间。以该次请求的成功记录核实稳定完成，不能只拿两条变化记录逆推去抖器。回到 IDLE 后保持目标可能重新锁定。`SUCCESS` 与 `LEFT_TARGET` 可同时出现，[请求当前是否就绪](../../src/main/java/frc/robot/superstructure/Superstructure.java#L199)还要核对原目标、动作是否仍有效和阻塞原因。单次请求的 `Action.ready()` 没有独立日志。SubZero 的 `Superstructure/Ready` 表示三机构能否一起完成当前阶段。下一动作是否执行还要看调用方和输出。

### SubZero 赛题

- `Superstructure/State`、`Mode`、`CoralLevel`、`Side`、`HeldPiece`、`Transfer` 和 `FaultReason` 按时刻对照。`StageTarget/*` 是本状态要求，`EffectiveElevatorMeters` 是净空限制后的允许高度。`Ready` 在每拍复核，`PowerIntent` 是保护覆盖前的动作意图。
- `Superstructure/Reef/WaitingReason`、`LockedReefSide`、`SideCloserToReef`、`AllianceKnown`、`LocalizationValid` 和 `ReefClampActive` 用于定位准备得分时的等待原因。结合 `PoseState` 和各相机决定读，不能以某一帧 Accepted 代替定位许可。
- `Simulation/Mechanisms` 只用于对照。REPLAY 比较 `Arm/Inputs`、`Intake/Inputs` 等输入产生的状态和显示。持料显示用 `RobotState/GamePieces/Coral` 或 `Algae`。自动事件和手动挡光都只改变设备反馈。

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
| 控制到点 vs 真值误差 | `Pathfinding/TargetPose`、`RobotState/Pose/FusedPose`、`Simulation/GroundTruth` |
| 自动生命周期与中断 | `Scheduler/Events`、`Scheduler/Command`、`Scheduler/Event`、`Scheduler/Interruptor` |
| 自动结果与阶段 | `Pathfinding/Result`、`Pathfinding/Stage`、`Pathfinding/Phase`、`Pathfinding/Passed`、`Pathfinding/Name` |
| 设备执行与请求 | `Drive/Request`、`Drive/State`、`RealOutputs/Drive/*` |
| 实车日志匹配运行 | `RealMetadata/RobotMode`、`RealMetadata/DriveCalibrationVersion`、`Pathfinding/Name`、`Scheduler/Events` |

实车日志匹配运行的字段（RobotMode、Pathfinding/Name、Scheduler/Events）已由本表覆盖。版本对应优先核对日志已有元数据与部署记录；当前 Robot.java 无 GitSHA/精确部署 commit，是明确缺口，不将当前 HEAD 当那次实测版本。

## 自动结果与驾驶摘要

`Pathfinding/TargetPose` 是控制器按当前路线和进度采样的参考位姿。检查选对路线时，先按[练习场景](verification-scenarios.md#3-可执行场景)确定预期终点，再分别核对成功时的参考位姿和估计位姿。选错路线也可能让这两份日志彼此吻合。

两种寻路命令用 `logAs(name, source)` 指定任务名和入口，分别写入 `Pathfinding/Name` 和 `Source`。省略时任务名取命令类名，来源留空。调度事件里的命令名始终用类名。`Passed` 只在实测位置和方向满足门要求后推进。若正赛在该门请求了机构动作，另看 `Superstructure/RequestStatus` 和 `BlockedBy`。

驾驶端可按 5 Hz 只取两个 NT 最新值。订阅 `/AdvantageKit/RealOutputs/RobotState/Health/Issues` 和 `/AdvantageKit/RealOutputs/Superstructure/BlockedBy`，调试再展开模块原始输入。复位中属于等待，空视觉帧不代表相机掉线。瞬态故障回看本地日志。其他客户端全量订阅时，总流量仍会增加。

### 动态寻路

按 `DriverStation/OpMode`、启动沿和 `Scheduler/Events` 定位命令。单点 Auto 和默认车的 Back 看 `PathfindToPose`，三桩看 `PathfindThroughPoses`。近点对位从 `Align/POSE` 追到 `DirectDriveToPose`，到位看 `Assist/AtGoal`。沿线驾驶从 `Align/LATERAL` 追到 `DirectDriveAlongLine`，到线看 `Assist/OnLine`。沿线允许纵向运动，`AtGoal` 始终为假。沿线缺驾驶输入源会记录 `Assist/Result=FAULT` 并停车。`Pathfinding/Source` 区分 `AUTONOMOUS` 和 `TELEOP`。预览看 `GoalPose` 和 `Waypoints`，启动当拍看 `Ready`，运行看 `Stage`，退出看 `Result`。遇到 `FAULT`，在同一拍核对 `RobotState/Pose/Precise`、联盟、`MapReady`、反馈输入、目标和跟偏。两项练习 Auto 还要查 `DriverStation/FMSAttached`。参见[实测场景](verification-scenarios.md#动态寻路)。

| 原始输入或输出前缀 | 字段 | 读法 |
| --- | --- | --- |
| `/Pathfinding/Map/` | Json、ReadError、Matched | 本次读取的 navgrid、读取错误及与内置原图的比对结果。结合 `/Field/` 恢复。地图无效时不规划 |
| `/Pathfinding/Editor/<任务>/` | Source、Error | 每次构造三桩 OpMode 时记录编辑文件或读取错误。未选择三桩时可以没有此项。回放不读本地点文件。解析失败看 `Pathfinding/InvalidTask/<任务>` |
| `/Pathfinding/Inputs/` | Points、Error | 本拍收到的原始 Translation2d[]（m）和库错误。点列为空表示本拍没有可用输入。位姿发布后、调度前采集，保留库另给的末端锚点 |
| `/Pathfinding/Feedback/` | KpXy、KpHeading | 直接对位、单点和多点共用。每趟启动时记录一次。保留无效值供同版回放重算拒动 |
| `/RealOutputs/Pathfinding/` | KpXy、KpHeading | 每次启动时清零，首次计算才记录实际纠偏系数。预览期间可能保留上一次的数值。详见[在线调参](../guidance/tuning.md#三桩在线调参) |
| 同上 | MapFile、MapReady、MapError、Ready | 只有启动时写 Ready。禁用期间该键可能还保留上一次结果。核对地图、全部目标、定位和站点 |
| 同上 | Waypoints、Passed | 有序目标和已通过的门数。门从 1 开始，单点的 Passed 保持 0 |
| 同上 | Name、Source、Stage、Phase | 任务名、入口、阶段和参考时间（s）。阶段为 PREVIEW、INACTIVE、WAITING、FOLLOWING、SETTLING 或 EXIT。`SETTLING` 表示参考进度受当前门限制，车可能仍在纠偏。终点停稳另查速度和 `Result` |
| 同上 | GoalPose、Trajectory、TargetPose | 终点、整趟轨迹的 Pose2d[] 和本拍参考，位置 m、朝向 rad。起点看调度启动当拍的 `RobotState/Pose/FusedPose` |
| 同上 | GenerationError、ErrorMeters、Result | 建轨错误、实测与当拍参考之间的距离（m）和结果。推杆接管为 MANUAL_OVERRIDE，松开、禁用或断连为 CANCELLED，其余为 SUCCESS、TIMEOUT、FAULT |

对齐 `Scheduler/Events` 中的 INITIALIZE、首次非空 Trajectory 和 `Drive/Request` 首次为 Velocity 的时间戳，分别得到交付与发速延迟。`LoggedOpModeRobot/FullCycleMS` 只表示全车周期。

禁用预览显示目标，多点任务另有点序。禁行点在首次搜索前令命令以 `Ready=false`、`FAULT` 退出。按本次请求首条非空 `Trajectory` 找交付拍。单点当拍开始跟随，三桩当拍仍为 Idle，下一拍进入 FOLLOWING。三桩圈数取自编辑文件，逐拍累加真值航向的最短角差核实六圈。取消时在 `EXIT` 当拍核对 `Result` 和调度事件，恢复预览时结果会清空。停车看 `Drive/Request`，Idle 和 Brake 时之前的 RequestedVelocity 可能保留。

回放用记录输入重建时间轨迹，不读本机地图或启动搜索。按时刻和解析后的 JSON 对比调度事件，单列全车周期与仿真真值。

### 启动限流故障

在 AdvantageScope 打开 `/RealOutputs/RobotState/Health/Issues`。每台读不到原限流配置的电机占一项，顺序与机构的 `LimitStatus` 数组一致。

| 故障码示例 | 含义 | 对应原始输入 |
| --- | --- | --- |
| `DRIVE_LIMIT_READ_FAILED/FL_STEER/RxTimeout` | 左前转向读取超时 | `/Drive/State/LimitStatus` 先行走（DRIVE）后转向（STEER），两组均按 FL、FR、BL、BR 排列 |
| `ELEVATOR_LIMIT_READ_FAILED/FOLLOWER/ConfigFailed` | 电梯从机读配置失败 | `/Elevator/Inputs/LimitStatus` 先主机（LEADER）后从机（FOLLOWER） |

只有 `BASELINE_` 开头的状态会生成这类故障码。单独的 `RxTimeout` 表示运行中写入超时，不能据此判定启动失败。

查 `/RealOutputs/AlertGroups/Power/errors` 定位总线和设备号。该电机继续使用设备原配置，换档、禁用或重连都不会恢复动态限流。排查设备与 CAN 连接后，重新启动机器人程序，确认读回成功并检查 `LimitConfirmedAmps`。回放时在 `/ReplayOutputs/RobotState/Health/Issues` 查看重算结果。回放不创建设备，设备告警看原日志的 `RealOutputs`。
