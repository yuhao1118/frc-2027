# 日志契约

核心输入每周期完整记录。显示降频可以减少仪表盘负担，不能裁掉高频批次、相机帧或身份字段。

| 路径 | 数据/单位 | 用途 |
| --- | --- | --- |
| `/RealMetadata/RobotMode`、DriveCalibrationVersion | 运行模式 / 标定版本 | 诊断当前身份，不用于回放重建 |
| `/Driver` | 摇杆、联盟 | 重算控制所需输入 |
| `/Drive/State` | 轮组、原始陀螺仪、采样数组、DAQ、电压/电流、5 Hz 温度/CAN 利用率和错误计数 | 不再依赖 Phoenix 已融合位姿重建定位；SIM 的 CAN 状态为 Unavailable |
| `/Vision/Frames` | 结构化 `FrameObservation` 数组及相机状态（@AutoLog，不经 Gson） | 曝光/发布/同步、标签数、距离、歧义、求解策略、独立航向、位姿；TagIds 与 TagCameraIndices 保存最新检测快照和逐项对应的相机来源 |
| `/RealOutputs/Vision/<逻辑名>/TagPoses` | `Pose3d[]`，检测标签在场地布局中的完整位置和朝向 | 逐相机三维识别线；不依赖定位接受，每周期发布，空数组清除旧线 |
| `/Vision/Sim/ProducerDroppedFrames` | 仅 SIM：生产端主动丢帧与交付队列溢出 | 与读取端裁剪（`/Vision/Frames/DroppedFrames`）区分；REPLAY 无此键 |
| `VisionSystemSim-main/Sim Field` | 仅 SIM：PhotonVision 标准 Field2d（经 Telemetry.log） | 机器人真值、相机安装位置、apriltag、二维可见目标；估计显示使用 Localization/FusedPose |
| CameraServer `sim-<代号>-<相机>-raw` / `-processed` | 仅 SIM：PhotonCameraSim 视频流（默认开） | 模拟相机画面；processed 流叠加标签检测角点/包围框，用 AdvantageScope Camera Streams 查看 |
| `/RealOutputs/Localization/*` | FusedPose、OdometryOnly、Quality、预测 | 当前、历史、预测与质量；相机决定在 Vision/<camera>/Decision |
| `/RealOutputs/Drive/*` | 请求/执行速度、模块目标、ForceX/Y、Request | generator 约束与设备执行 |
| `/RealOutputs/Auto/*`、`Assist/*` | 目标、沿/横轨误差、航向、反馈、结果 | 生命周期、连续段、收敛、失败原因 |
| `/RealOutputs/Scheduler/Events` | 每周期 JSON 事件数组 | 名称、requirements、初始化/结束/中断者；固定键保留同周期多个事件 |
| `/RealOutputs/Lights/Regions/*` | 来源、效果、进度、像素 | 分区仲裁与覆盖依据 |

回放走 AdvantageKit 原生 REPLAY 模式，输出在 `/ReplayOutputs/`；AdvantageKit WPILOGReader 会跳过旧 ReplayOutputs。日志用 AdvantageScope 查看。

日志不保存或恢复模块配置 JSON，不维护参数或轨迹哈希。标定版本是诊断元数据；重算使用当前代码和配置，设备输入仍以 `Logger.processInputs` 恢复的数据为准。

TagIds 与 TagCameraIndices 是新日志的必需输入，数组等长、索引指向 Cameras。单相机最新帧替换快照，无新帧保持，空帧或断连清空。REPLAY 按相同输入重建 TagPoses，不读取相机、仿真地图或旧格式补值。

没有独立 GroundTruth 的实车日志没有可用的真值误差样本。定位尚未初始化时的误差不能混入标称路径精度验收。
