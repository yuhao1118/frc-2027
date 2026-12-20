# 实施设计

1. 6766 和 12429 的生成输入仅队号不同。保留实测轮位、零偏、传动、增益、限流和速度。两队分别构造 `DriveConfig` 和 `PowerConfig`，均用 S1 经典 CAN、100 Hz 里程计和 CTRE PDP 13。
2. 恢复主线的 Drive、DriveIOCombatA/B、DriveIOPhoenix、DriveIOSim 和 MotorModels。生成配置使用 FusedCANcoder 和默认电压峰值。行走与转向沿用带 EnableFOC 的电压请求。无 Pro 时由设备回退，PathPlanner 仍使用主线的 FOC 电机模型。
3. 保留现有驾驶、保护、依赖和路线。本次只更新 PR，不部署。
