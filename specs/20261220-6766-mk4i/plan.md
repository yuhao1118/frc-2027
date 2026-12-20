# 6766 底盘配置如何生效

## FR-1 轮组和配电

1. 在 [swerve.json](../../generation/ctre/swerve.json) 维护轮位、偏置和传动。按 [CTRE 生成说明](../../docs/guidance/ctre-integration.md) 保留官方原始输出，复核 [TunerConstants6766](../../src/main/java/frc/robot/generated/TunerConstants6766.java) 的 Slot 0、限流和 12 V 轮速。重生成时要复核人工标定值。
2. [DriveConfig](../../src/main/java/frc/robot/subsystems/drive/DriveConfig.java) 从生成常量读取几何与速度。Drive 根据同一份配置选择 PathPlanner 的 X60 电机模型，避免 FOC 设置与实际请求不同。
3. [DriveIOCombatA](../../src/main/java/frc/robot/subsystems/drive/DriveIOCombatA.java) 为每次装配复制四组参数、增益和设备配置，在副本上选用 RemoteCANcoder 和 ±12 V 峰值。保留生成器的结构和默认反馈字段。
4. [PowerConfig](../../src/main/java/frc/robot/subsystems/power/PowerConfig.java) 的 A 工厂选择 CTRE PDP 13。电流回读、限流写入和保护状态机沿用原实现。

## FR-2 模式边界

12429 仍从 B 工厂和自身生成常量装配。SIM 使用 A 的独立副本。官方仿真分别推进两轴，只有仿真副本的耦合比为零，实车保留机械耦合补偿。REPLAY 读取 A 的模型和日志输入，空 IO 不建设备。

## FR-3 保持不变的行为

继续使用现有 Drive、位姿估计、手柄绑定、调度周期和日志字段。下次换 6766 编码器只更新 A 的生成输入、输出和对应测试。若变更 12429，直接从 B 的生成输入开始，不能套用本次零位。现有 Choreo 文件留给独立的路线标定任务。
