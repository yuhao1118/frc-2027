# 验收计划

MacBook Air 预计 1–3 分钟，上限 5 分钟。优先覆盖两条使用路径。

1. 编译并用 PathfindToPoseTest、FollowPathTest 检查真实调度器下的串联、落点、停滞、失准、撤销和重启。用 SuperstructureTest 对照模板涉及的交接。
2. 用整车 pathfind-three-post 检查装配、寻路接入、多点穿越和终点停车。SimHardwareTest 对照服务装配和失败退出。核查文档链接与差异。沿用原验收条件，不调整物理参数或控制门槛。

单点与多点分开取证。增加 RobotContainerTest 的 Back 入口，以及 pathfind-cycle 的单点停车与电梯端口联动。遇到真值失败时，用 b9ff288 同工况作对照。供电问题复用 PowerManagerTest 与 PowerDistributionSimTest。拆分命令后复跑上述七个测试类，验证默认期限、长短自定义期限、无效值、预览锁定与途中停滞独立计时，保留前述整车对照。链式配置改动后用 pathfind-cancel 与 pathfind-follow-cancel 复核整车取消和控制权交接。链式配置由真实调度器核对漏配、空列表、预览锁定、重复调度及取消后的轮组输出。复核含 ElevatorResetTest 的根测试和 CI。见[实测结果](report.md)。
