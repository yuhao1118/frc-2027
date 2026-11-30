# 日志契约

核心输入每周期完整记录。显示降频可以减少仪表盘负担，不能裁掉高频批次、相机帧或身份字段。

| 路径 | 数据/单位 | 用途 |
| --- | --- | --- |
| `/RealMetadata/RobotProfile*`、RobotTeam、CalibrationVersion | profile JSON / SHA256 / 队号 | 启动前恢复原身份，校验配置 |
| `/Runtime/Clock`、`/Driver`、`/Auto/Selection` | 秒、禁用、摇杆、选择、联盟 | 重算控制所需输入 |
| `/Drive/State` | 轮组、原始陀螺仪、采样数组、DAQ、电压/电流、5 Hz 温度/CAN 利用率和错误计数 | 不再依赖 Phoenix 已融合位姿重建定位；SIM 的 CAN 状态为 Unavailable |
| `/Vision/Frames` | 完整 CameraFrame JSON 数组 | 曝光/发布/同步、标签、质量、外参求解结果 |
| `/RealOutputs/Localization/*` | FusedPose、OdometryOnly、Quality、预测 | 当前、历史、预测与质量；相机决定在 Vision/<camera>/Decision |
| `/RealOutputs/Drive/*` | 请求/执行速度、模块目标、ForceX/Y、Request | generator 约束与设备执行 |
| `/RealOutputs/Auto/*`、`Assist/*` | 目标、沿/横轨误差、航向、反馈、结果 | 生命周期、连续段、收敛、失败原因 |
| `/RealOutputs/Scheduler/Events` | 每周期 JSON 事件数组 | 名称、requirements、初始化/结束/中断者；固定键保留同周期多个事件 |
| `/RealOutputs/Lights/Regions/*` | 来源、效果、进度、像素 | 分区仲裁与覆盖依据 |

回放走 AdvantageKit 原生 REPLAY 模式，输出在 `/ReplayOutputs/`；AdvantageKit WPILOGReader 会跳过旧 ReplayOutputs。日志用 AdvantageScope 查看。

没有独立 GroundTruth 的实车日志没有可用的真值误差样本。定位尚未初始化时的误差不能混入标称路径精度验收。
