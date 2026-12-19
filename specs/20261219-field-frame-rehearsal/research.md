# 调研记录

## 上游变化与本项目

- [WPILib #9590](https://github.com/wpilibsuite/allwpilib/pull/9590) 调整场地原点和方向。测试输入取 [allwpilib c656bb8 的 2026-rebuilt-welded.json](https://github.com/wpilibsuite/allwpilib/blob/c656bb81420a2412cf43d79dcf1f6c7c534b3ec5/fields/src/main/native/resources/org/wpilib/fields/frc/2026-rebuilt-welded.json)，随附[上游许可](https://github.com/wpilibsuite/allwpilib/blob/c656bb81420a2412cf43d79dcf1f6c7c534b3ec5/LICENSE.md)。与本项目 `59b67ff` 的 alpha-8 比较，32 个 ID 相同，1 号从约 (11.878, 7.425, 180°) 变成 (−3.607, −3.390, 0°)。以场心半长、半宽分别减去原始坐标时，平面残差最大约 1.6×10⁻¹⁴ m。只核对尺寸、ID 或相同文件名无法发现混用。
- [Choreo 在 Chief Delphi 的过渡说明](https://www.chiefdelphi.com/t/official-choreo-systemcore-offseason-use/522484) 和 [3061 的迁移讨论](https://github.com/HuskieRobotics/3061-lib/pull/189) 提醒逐项核对工具版本。以本项目实际解析为准。当前 `FieldGeometry.contains` 会拒绝 (−5,1)，而场心版本中它在场内。放宽边界无法纠正 180° 航向误差，采用加载时检查和成对测试。
- [1678 2026 · 0f403dd · AutoModeBase](https://github.com/frc1678/C2026-Public/blob/0f403dd8f3ad1f7d0dbe0c1bd23b24c210f41677/src/main/java/frc/robot/autos/AutoModeBase.java#L149-L164) 给终点和采样传入同一联盟标志。采用同一侧贯穿整段的约束。6766 已在取轨迹时换边，后续采样不再换边。
- [2910 2026 · 921c85b · FieldConstants](https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/constants/FieldConstants.java#L41-L53) 以长宽减蓝方坐标、朝向加 π 给出红方起点。用于验收的独立预期，不在生产中维护两套坐标表。
- [254 2025 · ae1aa58 · DriveMaintainingHeadingCommand](https://github.com/Team254/FRC-2025-Public/blob/ae1aa582b1cadb8462e6cb90718880d11a8f42b1/src/main/java/com/team254/frc2025/commands/DriveMaintainingHeadingCommand.java#L80-L91) 在驾驶输入上处理红方符号。采用驾驶视角与场地位姿分离的边界，保留现有 DriverControls 的航向处理。
- [6328 2026 · 5f53c92 · AllianceFlipUtil](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/util/geometry/AllianceFlipUtil.java#L15-L56) 同时变换位置和朝向。适合验证当前场地，不据此推断 2027 对称方式。
