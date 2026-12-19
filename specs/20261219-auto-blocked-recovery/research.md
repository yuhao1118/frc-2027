# 调研记录

## 公开实战与边界

- [1678 C2026 0f403dd · LeftSweep](https://github.com/frc1678/C2026-Public/blob/0f403dd8f3ad1f7d0dbe0c1bd23b24c210f41677/src/main/java/frc/robot/autos/midline/LeftSweep.java#L34-L46) 给部分段开启恢复。[AutoModeBase](https://github.com/frc1678/C2026-Public/blob/0f403dd8f3ad1f7d0dbe0c1bd23b24c210f41677/src/main/java/frc/robot/autos/AutoModeBase.java#L117-L187) 对照实测与轨迹速度，在中区、距终点足够远时经持续判定触发恢复。[AutoConstants](https://github.com/frc1678/C2026-Public/blob/0f403dd8f3ad1f7d0dbe0c1bd23b24c210f41677/src/main/java/frc/robot/autos/AutoConstants.java#L21-L31) 的速度比例 45%、0.15 s、3 m/s 等服务于其场地。采用按段开启、低速比、远离目标和持续判定。无场地先验时，不采用固定方向开环 0.4 s 后直奔终点。
- [2910 2026 921c85b · AutoFactory](https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/autos/AutoFactory.java#L82-L111) 以连续目标点、机构动作和时间限制组织任务。借鉴进度取决于实际到达，原有 Choreo 和标记保留，避免赛前重写路径工具。
- [254 2025 ae1aa58 · PathfindingAuto.getNextAction](https://github.com/Team254/FRC-2025-Public/blob/ae1aa582b1cadb8462e6cb90718880d11a8f42b1/src/main/java/com/team254/frc2025/auto/PathfindingAuto.java#L124-L150) 将步骤选择放在上层。原段成功才准继续，恢复不改变任务序列。
- [6328 2026 5f53c92 · AutoCommands.getDynamicBounds](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/commands/auto/AutoCommands.java#L619-L672) 读取其他机器人的位置并划分场地区域。当前没有同等级障碍物信息，不做绕行或自由空间判断。
- [Chief Delphi 时间轨迹讨论 #19](https://www.chiefdelphi.com/t/time-parameterized-auto-path-following-has-huge-tradeoffs/518444/19) 描述大误差时暂停跟随并修正，强调对定位的依赖。[自动纠错讨论](https://www.chiefdelphi.com/t/how-do-self-correcting-autos-work/525111) 提醒直达未来目标可能穿过障碍。由此选用冻结点、小范围试探、明确退出。

## 本地对照

`59b67ff` 的 GatedTrajectoryFollower 只会在未通过的门口停住时间。普通段延迟可能导致追赶未来参考。#14 模块暂停 200 ms 时真值从 0.726 降至 0.131 m/s 随后自行恢复，需作为短扰动反例。#14 的仿真无接触模型。正式试验不能以触发开关直接判定受阻。
