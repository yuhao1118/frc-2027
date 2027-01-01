# 实施计划

1. commands/drive 下的 PathfindToPose、FollowPath 和 PathfindThenFollowPath 各自实现 Command。删除 NavigationCommand，拆开两个点列命令，PracticeThreePostOpMode 直接持有 PathfindThenFollowPath。每条命令的 run 直接调用自己的原生运动与 Coroutine.await。原生搜索、接续、终止和停车输出保持不变。
2. pathplanning/PathPlannerBridge 负责点列构造、本车导航许可、瞬时静止和停车判据以及共用的日志字段。计时与结果留在各自命令内。只有单点处理手动接管并使用本次可达落点。寻路接入检查本次 MotionResult，停车目标取点列末点。直接跟随不需要寻路结果。保留两种寻路命令的具体失败原因。
3. 三条命令都允许用 withStopTimeout 设置正有限秒数。默认 2 s，预览或运行后锁定。原生运动结束后开始计时，位置、航向、外推航向及实测速度连续达标 100 ms 才成功。偏离只重置稳定时间。途中停滞仍独立按 2 s 判断。超时停车，不追加追点或修改依赖。
4. DriveAssembly 和 ElevatorAssembly 在 SIM 分支取得设备端，RobotContainer.create 交给原有 SimHardware。更换 IO 实现只影响模块装配。控制、设备所有权、线程和关闭顺序不变。
5. docs/reference 下两份指南按职责链接实际代码和测试，删除重复算法。换赛题时从真实图的入口读到退出，不照抄电梯特有的目标。
