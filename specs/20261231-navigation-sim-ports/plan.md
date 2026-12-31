# 实施计划

1. 在 commands/drive 内把 PathfindToPose 和 FollowPath 已有的共同调度步骤移到包内 NavigationCommand。具体命令直接调用原生 API，PathfindThenFollowPath 继续复用点列构造。只保留一个正常运行顺序，避免每次加停车条件都要在两个命令分别调整，也不引入路由器或模式枚举。
2. 定位许可不能替代速度有限性，起点可通行不能替代行驶期间场界检查。停滞条件只计一次，原生结束后才按本次落点判定实际停车。只在 PathfindToPose 读取手动接管。两种寻路命令各自清空并接收本次 MotionResult，保留无路、中断和未启动的具体原因。直接跟随没有寻路回调，检查调度结果。单点允许附近空格，多点检查每个指定点，接入结果不能代替终点。
3. DriveAssembly 和 ElevatorAssembly 在 SIM 分支取得设备端，RobotContainer.create 交给原有 SimHardware。更换 IO 实现只影响模块装配。控制、设备所有权、线程和关闭顺序不变。
4. docs/reference 下两份指南按职责链接实际代码和测试，删除重复算法。换赛题时从真实图的入口读到退出，不照抄电梯特有的目标。
