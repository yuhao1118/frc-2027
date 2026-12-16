# 技术依据 · r2

基线 2691d92。以 [根流程](../../AGENTS.md)、[上层规则](../../src/main/java/frc/robot/superstructure/AGENTS.md)、[自动规则](../../src/main/java/frc/robot/pathplanning/AGENTS.md)、[机构模板](../../docs/reference/module-template.md) 和 [日志契约](../../docs/reference/logging.md) 为界。只改软件决策和衔接，不改 CTRE 请求、装配与物理模型。

- [AutoFactory](../../src/main/java/frc/robot/opmode/auto/AutoFactory.java#L41) 在构造跟随前拦截空缓存并走 UnknownAuto，绕过了 FollowTrajectory 的 FAULT。每次传 true，且 [DriveIOSim](../../src/main/java/frc/robot/subsystems/drive/DriveIOSim.java#L84) 会重摆模型。straight 和 arc 都从 (2,2,0) 出发，各自无事件，不可直接串接。
- [FollowTrajectory.step](../../src/main/java/frc/robot/commands/drive/FollowTrajectory.java#L104) 先推进算法，Drive.runVelocity 才拦截定位异常。[GatedTrajectoryFollower.passGate](../../src/main/java/frc/robot/pathplanning/GatedTrajectoryFollower.java) 只在实际过门后增加 gateIndex。用这个数可以区分卡门和确认通过。
- [ElevatorGraph](../../src/main/java/frc/robot/superstructure/ElevatorGraph.java) 当前所有动作 onExit 都 commit，完成转移固定回 idle。核对 [WPILib alpha-8 StateMachine.run](https://github.com/wpilibsuite/allwpilib/blob/v2027.0.0-alpha-8/commandsv3/src/main/java/org/wpilib/command3/StateMachine.java#L167-L221)，运行中条件和命令结束后的转移分开求值，退出回调均先于目标求值。因此同拍到位和新请求需要调度复现，尚未断言实测丢失。[Coroutine.await](https://github.com/wpilibsuite/allwpilib/blob/v2027.0.0-alpha-8/commandsv3/src/main/java/org/wpilib/command3/Coroutine.java#L431-L475) 的调度结果无法证明业务成功。
- [Elevator](../../src/main/java/frc/robot/subsystems/elevator/Elevator.java) 的 atTarget 有稳定去抖，日志 AtGoal 仅看当下容差、使能和连接。用命令稳定完成作证据，不把显示键当条件。
- [254 · 2025 ae1aa58 · SuperstructureStateMachine.java](https://github.com/Team254/FRC-2025-Public/blob/ae1aa582b1cadb8462e6cb90718880d11a8f42b1/src/main/java/com/team254/frc2025/subsystems/superstructure/SuperstructureStateMachine.java#L174-L180) · isStable 判断是否仍在转移。借鉴业务稳定性与运动指令分离，保留原生 v3 状态图。
- [2910 · 2026 921c85b · IntakeSubsystem.java](https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/subsystems/intake/IntakeSubsystem.java#L61-L76) · periodic 同时记录 wantedState 和 systemState。借鉴观察请求和执行的差异，避免各机构再实现业务状态机。
- [1678 · 2026 0f403dd · Superstructure.java](https://github.com/frc1678/C2026-Public/blob/0f403dd8f3ad1f7d0dbe0c1bd23b24c210f41677/src/main/java/frc/robot/subsystems/superstructure/Superstructure.java#L1074-L1084) · prefillReady 与 prefillDone 读取不同去抖条件。沿用开始许可与完成证据分离，具体传感器等开题。
- [NT4 订阅规范](https://github.com/wpilibsuite/allwpilib/blob/v2027.0.0-alpha-8/ntcore/doc/networktables4.adoc#L433-L460) 的 periodic、all、prefix 支持精确订阅及只看最新值。实际流量需测，其他全量订阅端仍会影响总量。本工程已有 NT4Publisher 与 WPILOGWriter，不能把 Logger.recordOutput 假设为只写盘。
- 1778 验证分支 72f68bc 的 src/test/java/frc/robot/subsystems/superstructure/SuperstructureTest.java 有中断、换档与故障恢复用例。只借边界，不重建旧季机构。

## r2 的依据

- 本机 2027.0.0-alpha-8 源码 [Coroutine.await](https://github.com/wpilibsuite/allwpilib/blob/v2027.0.0-alpha-8/commandsv3/src/main/java/org/wpilib/command3/Coroutine.java#L450-L477) 和 [waitUntil](https://github.com/wpilibsuite/allwpilib/blob/v2027.0.0-alpha-8/commandsv3/src/main/java/org/wpilib/command3/Coroutine.java#L772-L795) 已支持取消传播和限时等待。用原生等待和条件分支即可。正常返回也可能是路线 FAULT，裸 sequence 不能判断路线是否成功。
- 工作区的 AutoFactory.Routine 把门、动作次数、段数、等待与日志绑在一起，实际只被 AutoFactoryTest 使用。删除它不会减少当前可选模式。保留跟随器的过门事实和本次 Action 的完成、撤回语义，避免把两类判断搬进工厂。原生并行组也不能让两个命令同时持有 Drive。
