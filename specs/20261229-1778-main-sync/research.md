# 同步依据

- 分叉点 f994f93。对 73cbbe3 与 6ee8a5b 运行 `git merge-tree --write-tree --name-only --no-messages`，60 个冲突路径中，机器人生产目录 12 个，普通及整车测试 15 个，simulation 25 个（含说明），其余构建及文档 8 个。整文件选一侧会丢车型或导航。
- [主线架构](https://github.com/yuhao1118/frc-2027/blob/73cbbe32781a9ec3fcb95864a135c3f2ecfd04c2/docs/reference/commands-v3-architecture.md#L26-L31)已经要求控制层提交请求，机构图不读按钮。[上方向键](https://github.com/yuhao1118/frc-2027/blob/73cbbe32781a9ec3fcb95864a135c3f2ecfd04c2/src/main/java/frc/robot/controls/ControlBindings.java#L45-L50)只提交 `requestUpper`，[电梯图](https://github.com/yuhao1118/frc-2027/blob/73cbbe32781a9ec3fcb95864a135c3f2ecfd04c2/src/main/java/frc/robot/superstructure/ElevatorGraph.java#L44-L78)从请求和机构反馈决定转移。[RobotOpMode](https://github.com/yuhao1118/frc-2027/blob/73cbbe32781a9ec3fcb95864a135c3f2ecfd04c2/src/main/java/frc/robot/opmode/RobotOpMode.java#L19-L28)启动、取消这一张根图。主线现有练习用不到赛题模式和持料状态。
- 主线 [模块角色表](https://github.com/yuhao1118/frc-2027/blob/73cbbe32781a9ec3fcb95864a135c3f2ecfd04c2/src/main/java/frc/robot/superstructure/AGENTS.md#L7-L15)规定引入新角色时再更新表和模板。[接入步骤](https://github.com/yuhao1118/frc-2027/blob/73cbbe32781a9ec3fcb95864a135c3f2ecfd04c2/docs/reference/superstructure-template.md#L86-L92)已允许按需拆出机构联动解算。SubZero 的两个图都要避让，故只在本候选补这一项。将来主线出现真正的多步遥控任务时，可由具体 Teleop 通过 v3 Coroutine 等待、检查对应动作结果并决定下一步。控制层和根图都无需再造任务调度器。
- [1778 装配](https://github.com/yuhao1118/frc-2027/blob/6ee8a5bf39da36ad83e770ff24b0eb740e6744ab/src/main/java/frc/robot/RobotContainer.java#L166-L180)把 DriverControls 注入 GameContext。[CoralGraph](https://github.com/yuhao1118/frc-2027/blob/6ee8a5bf39da36ad83e770ff24b0eb740e6744ab/src/main/java/frc/robot/superstructure/CoralGraph.java#L238-L264)区分挡光前松键和确认后交接。保留状态转移，去除按钮名依赖。
- 依照主线[仿真目录与改名表](../20261223-simulation-layout/plan.md)，模型和同包测试分别置于 `simulation/robots/subzero-2025/java/subzero/` 和 `src/test/java/subzero/`。旧包名只在历史记录中保留。桌面入口仍只注册 `combata.CombatASimulation`。
- 旧工作区 HEAD 同远端，尚在接入 00c5464。其暂存区还包含未提交的场地碰撞和 subzero-barge。只借鉴包迁移，保留远端的模型范围。

## 操作意图的参照

复用本次键位研究已核对的比赛源码。分支兼容性以两端代码为准。

| 参照 | 可用的经验 |
| --- | --- |
| [254 · 2025 ModalControls](https://github.com/Team254/FRC-2025-Public/blob/ae1aa582b1cadb8462e6cb90718880d11a8f42b1/src/main/java/com/team254/frc2025/controlboard/ModalControls.java#L84-L96) | 在输入处解释组合和互斥。保留现有快照，避免额外触发框架 |
| [1678 · 2026 Superstructure](https://github.com/frc1678/C2026-Public/blob/0f403dd8f3ad1f7d0dbe0c1bd23b24c210f41677/src/main/java/frc/robot/subsystems/Superstructure.java#L559-L646) | 持续放行条件归机构协调，换键不碰互锁 |
| [2910 · 2026 RobotContainer](https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/RobotContainer.java#L238-L263) | 松键覆盖其他操作的风险。保留 1778 按阶段处理释放的语义 |
