# 实施计划

1. commands/drive 下的 PathfindToPose、FollowPath 和 PathfindThenFollowPath 各自实现 Command。删除 NavigationCommand，拆开两个点列命令，PracticeThreePostOpMode 直接持有 PathfindThenFollowPath。每条命令的 run 直接调用自己的原生运动与 Coroutine.await。原生搜索、接续、终止和停车输出保持不变。
2. 容器在创建 PathPlannerBridge 时传入控制时钟。命令只接收 bridge，预览和发车用同一份目标或点列快照。点列显式传空立即拒绝，未设置目标或点列时预览清空旧目标并提示 INVALID_GOAL，调度时拒绝起步。命令读取本次增益，bridge.checkStart 按地图、目标、起点、起步速度、增益与许可依次报告首个拒绝原因。命令随后调用 bridge.createCommands 创建 PathPlannerCommands。单点只检查目标在场内且航向有效，允许搜索器选择附近空格。点列要求每点可通行。
3. run 内用原生 Pathfinding、PathPlannerPath、Command 和 Coroutine.await。只在寻路命令接收 MotionResult，只有单点支持接管并使用可达落点，寻路接入仍按末点停车。轮组输出检查本次调度编号与驾驶许可，避免退出后迟到的输出。外层 onExit 停车。
4. 三条命令都允许用 withStopTimeout 设置正有限秒数。默认 2 s，预览或运行后锁定。原生运动结束后由 bridge.awaitStop 开始计时，位置、航向、外推航向及实测速度连续达标 100 ms 才成功。偏离只重置稳定时间。途中停滞仍独立按 2 s 判断。超时停车，不追加追点或修改依赖。
5. DriveAssembly 和 ElevatorAssembly 在 SIM 分支取得设备端，RobotContainer.create 交给原有 SimHardware。更换 IO 实现只影响模块装配。控制、设备所有权、线程和关闭顺序不变。
6. docs/reference 下两份指南按职责链接实际代码和测试，删除重复算法。换赛题时从真实图的入口读到退出，不照抄电梯特有的目标。
