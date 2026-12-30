# 技术调研

固定技术任务的调研方法：对比三队相关赛季源码、本项目现状和需求目标，记录证据和取舍。

## 1. 调研范围

根据任务类型选择相关调研：

| 任务类型 | 调研对象 |
| --- | --- |
| 底盘/驾驶 | 三队 swerve 驱动、IO、轮组几何处理 |
| 定位/视觉 | 三队融合策略、视觉 IO、时间对齐 |
| 自动/路径 | 三队轨迹装载、跟随器、过点策略 |
| 机构/灯效 | 三队对应子系统模式、命令集成 |
| 纯文案/文档 | 无相关 FRC 实现时写"不适用" |

不强制扫描五个仓库全部代码。只看与需求相关的主题和文件。

## 2. 五个参考仓库

| 仓库 | clone 目标名 | 赛季 |
| --- | --- | --- |
| https://github.com/frc1678/C2025-Public.git | 1678-2025 | 2025 |
| https://github.com/frc1678/C2026-Public.git | 1678-2026 | 2026 |
| https://github.com/FRCTeam2910/2025CompetitionRobot-Public.git | 2910-2025 | 2025 |
| https://github.com/FRCTeam2910/2026CompetitionRobot-Public.git | 2910-2026 | 2026 |
| https://github.com/Team254/FRC-2025-Public.git | 254-2025 | 2025 |

仓库只供研究，不编译为本项目依赖。搭建方式见 [工作区搭建](workspace-setup.md)。

## 3. 记录内容

每条调研记录：

- 仓库名 / commit / 文件路径 / 关键符号
- 做了什么、怎么做的
- 证据（代码片段或行为描述）
- 采用 / 不采用，及原因

例如调研桌面构建：1678 的 2026、2910 的 2026 和 254 的 2025 `build.gradle` 都使用标准的 `wpi.platforms.desktop` 配置 JNI，而它们的 Java 版本仍是 17。本项目保留标准桌面依赖声明方式，但使用自己的 Java 25 / 2027 依赖，进一步核对每个 vendor 的平台覆盖。

这条比较的源码依据是 [1678（0f403dd）](https://github.com/frc1678/C2026-Public/blob/0f403dd8f3ad1f7d0dbe0c1bd23b24c210f41677/build.gradle)、[2910（921c85b）](https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/build.gradle)、[254（ae1aa58）](https://github.com/Team254/FRC-2025-Public/blob/ae1aa582b1cadb8462e6cb90718880d11a8f42b1/build.gradle)，比较对象为 [本项目构建](../../build.gradle)。不能把它写成三个队伍已验证本项目跨平台运行。

## 4. 注意事项

- **不盲搬 2025/2026 代码。** 参考仓库使用 Java 17、`edu.wpi.*` 包和 roboRIO 目标；本项目使用 Java 25、`org.wpilib.*` 包和 SystemCore 目标。包名、API、设备类型和部署目标不同。
- **查框架语义优先官方文档。** WPILib 2027 Beta 1 的 API 可能与 2025/2026 不同，以官方文档和本项目实际代码为准。
- **不为采用而采用。** 相同目标已有实现时先复用本项目能力；采用外部做法前说明适用条件、与现有架构的差异和验证方式。
- 调研结果 Full 写 `research.md`，Lite 写在 `spec.md` 的相关调研节。
