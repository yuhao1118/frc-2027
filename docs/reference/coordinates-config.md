# 坐标、时间与配置

所有控制位姿固定在蓝方场地坐标。切换联盟只变换目标和驾驶员视角，不旋转估计器或重复镜像。

| 数据 | 单位/坐标 | 来源与状态 |
| --- | --- | --- |
| Pose2d、目标、相机位姿 | m、rad；场地 X/Y，逆时针为正 | Localization / Choreo / wpiblue |
| ChassisVelocities、模块目标轮力 | m/s、rad/s、N；机器人 X 前、Y 左 | 控制器转换一次，generator 解算 |
| 模块数组 | FL / FR / BL / BR；sample-major 展平 | 每个采样时间后接四轮 |
| IMU / 轮组时间 | WPILib 秒；原生日志时间戳 ns | Phoenix 偏移启动时测量；各缓存信号时间另记 |
| 相机曝光 / 发布 | 同一 WPILib 秒基准 | 曝光时刻用于融合，发布时刻用于年龄/同步诊断 |
| 相机外参 / Pigeon 安装角 | 相机 m/rad；Pigeon 度 | profile，当前未标定 |
| 预测位姿 | SE(2) 恒速度；最长 0.25 s | 独立输出，不写回估计器；拒绝过期和历史越界 |

配置分三层：真正全局的主周期与机器人代号在 Constants；模块算法常量在 TrajectoryConstants 等；机器人硬件与模型在各模块 *Config（DriveConfig/VisionConfig/LightsConfig），A/B 差异由各 *Config 的 combatA()/combatB() 承载。所有可变控制状态属于实例。

SIM 用 CombatA 配置，可用 `frc.sim.pose / seed / alliance` 设置初始真值、噪声与联盟。`pose=x,y,yawDegrees` 只在 DriveAssembly 创建物理世界时使用；自动 reset 不重设真值。

REPLAY 从原日志读取 team、完整 profile JSON、SHA256 和标定版本；缺字段或校验错误在创建设备前拒绝。旧 Phoenix 位姿快照日志不满足原始采样回放契约。
