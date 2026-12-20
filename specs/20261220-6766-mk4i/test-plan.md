# 测试计划

| 范围 | 动作 | 判据与证据 |
| --- | --- | --- |
| FR-1 配置和桌面 JNI | JDK 25 执行 `./gradlew build` | 逐角检查 ID、方向、偏置、中心距、传动和电流限制。回读左前 RemoteCANcoder 11，检查行走为 VelocityVoltage，四轮跟踪 1 m/s，零速转舵无明显漂移 |
| FR-2 两车与模式 | 同一构建内运行 RobotIdentityTest、DriveIOSimTest、PowerConfigTest，走读模式选择 | A 使用 100 Hz、非 FOC 和 CTRE 13。B 保留 250 Hz、FOC 和 REV 1。SIM 副本不污染 A，REPLAY 不建真实设备 |
| FR-3 手柄与整车 | `./gradlew simChecks` 和 `./gradlew simAcceptance -Pscenario=teleop` | 输入前推后车速超过 0.1 m/s。转向接管后按住不得重启，重新按键可恢复对齐，断连取消，禁用后请求 Idle。保留当次日志判读和 AdvantageScope 截图 |
| FR-1、FR-3 实车 | 6766 现场负责人已授权禁用下载，现场人员负责使能、驾驶及急停 | 确认 COMBAT_A 和标定版本，观察八路供电反馈、里程计与行驶请求，驾驶结果由现场确认 |

本次交付沿用已完成的现场验收。12429 只做配置回归，自动路线、地面负载和独立日志回放另行验证。
