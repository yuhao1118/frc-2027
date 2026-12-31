# 实施计划

1. [PhoenixElevator](../../simulation/devices/ctre/PhoenixElevator.java)读取现有模型的米制位置、速度。[PhysicsLoop](../../simulation/robots/combat-a/java/combata/world/PhysicsLoop.java)在初始批次及每次推进电梯后把两项随 Batch 交出。电梯按设备批次推进，不能把批末读数填进每个 1 ms 子步。[WorldLog](../../simulation/robots/combat-a/java/combata/logging/WorldLog.java)在主线程写原键，[Elevator](../../src/main/java/frc/robot/subsystems/elevator/Elevator.java)只保留机构日志。实车与回放不重建物理真值。
2. [ElevatorChecks](../../src/simtest/java/frc/robot/elevator/ElevatorChecks.java)对照任务高度、反馈和模型，保留反馈稳定时间。联动场景复用同一到位检查。换卷筒时，无需给控制程序提供真值。
3. [PathfindChecks](../../src/simtest/java/frc/robot/course/PathfindChecks.java)用简短断言区分位置、航向、线速度和角速度。[单点与多点命令](../../src/main/java/frc/robot/commands/drive/)在启动检查中直接写 Pathfinding/Reason。升降练习未调度导航时，PracticeCycleOpMode 在自己的 Result 记录练习许可或原有机构阻塞原因。已有训练布局显示 Reason。
4. 同步日志契约、验收场景与 AdvantageScope 读图入口。按[电机手册](../../docs/guidance/ctre-motor-best-practices.md)及[底盘接入](../../docs/guidance/ctre-integration.md)保持设备采样、换算、闭环和动力学原样。
