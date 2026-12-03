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

全局主周期与代号在 Constants，算法常量在 TrajectoryConstants 等。CTRE 硬件参数由官方 A/B 生成常量提供；DriveConfig 读取共享几何，另存控制限制、质量、惯量和标定状态。相机与灯效采用普通 Java Config，A/B 差异由各自工厂承载，配置集合不可变。所有可变控制状态属于实例。

SIM 用 CombatA 配置，可用 `frc.sim.pose / seed / alliance` 设置初始真值、噪声与联盟。`pose=x,y,yawDegrees` 只在 DriveAssembly 创建物理世界时使用；自动 reset 不重设真值。

REPLAY 由 AdvantageKit `WPILOGReader` 和 `Logger.processInputs` 恢复原始轮组、相机、手柄与设备输入，再用当前代码和参数重算控制。参数不从配置 JSON 恢复，不进行项目哈希检查。只有 Phoenix 位姿快照的日志缺少重算所需的原始输入。
