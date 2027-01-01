# 导航与仿真装配评审

基于 b9ff288，在 PR #50 待审。编译、选定测试和两项整车取消场景通过。此前完整三桩与升降联动在改动版和基线均未通过，本轮保留对照。

## 从入口看改动

- Auto 和 Back 只传入 `container.pathPlanner()`，再用 `withGoalPose` 或 `withWaypoints` 配置目标。点列取快照，显式空列表立即报错，漏配不能发车。首次预览或运行后锁定配置。三条命令各自实现 Command，在 run 内直接调用原生方法和 Coroutine.await。[PathPlannerBridge](../../src/main/java/frc/robot/pathplanning/PathPlannerBridge.java) 提供本车时钟、发车检查、点列构造、原生命令工厂和停车确认。
- [PathfindToPose](../../src/main/java/frc/robot/commands/drive/PathfindToPose.java) 确认原生落点。[FollowPath](../../src/main/java/frc/robot/commands/drive/FollowPath.java) 核对所有必经点。[PathfindThenFollowPath](../../src/main/java/frc/robot/commands/drive/PathfindThenFollowPath.java) 先核对接入结果，仍按末点停车。停滞计时直接使用中断时的结果。删除跟随结束后与停车循环入口紧邻的重复许可检查。子命令最后一次写轮组时仍查许可，外层退出时仍停车。
- 多种起步错误同时存在时，统一按地图、目标、起点、速度、增益、许可的顺序报告首个原因。只有单点读取手动接管。单点和寻路接入各自清空并接收本次 MotionResult，优先报告接管（单点）和停滞，再记录 NO_ROUTE、INTERRUPTED 或未收到回调时的 NOT_STARTED。直接跟随无回调，调度失败仍记 UNSAFE。默认行为不变。withStopTimeout 只改变原生运动结束后的等待期限，超时退出，未追加跟随。
- [RobotContainer.create](../../src/main/java/frc/robot/RobotContainer.java) 接收装配模块借出的模拟端，底盘与电梯的 Built 不再暴露 IO。只有 SIM 创建端口。实车、回放的设备选择及退出关闭顺序保持原样。
- [新机构](../../docs/reference/module-template.md)与[根图](../../docs/reference/superstructure-template.md)直接引用电梯和测试，替代三个独立的伪代码模板。新流程可以跟踪同拍请求，调整限流或复位参数仍从各机构配置进入。

## 生产 Java 文件行数

按完整文件计，含注释与空行。本轮比 75db349 净减 52 行，整个 PR 相对 main 净增 215 行。寻路接入命令现在独立承担原先继承的生命周期和配置。共用检查和停车等待集中到已有的 Bridge。

| 文件 | main | 75db349 | 本轮 |
| --- | ---: | ---: | ---: |
| RobotContainer.java | 348 | 348 | 349 |
| DirectDriveToPose.java | 222 | 222 | 222 |
| FollowPath.java | 191 | 218 | 173 |
| PathfindThenFollowPath.java | 45 | 227 | 180 |
| PathfindToPose.java | 245 | 229 | 191 |
| ControlBindings.java | 136 | 136 | 137 |
| PracticeCycleOpMode.java | 143 | 143 | 144 |
| PracticeNavigateToGoalOpMode.java | 44 | 44 | 45 |
| PracticeThreePostOpMode.java | 78 | 77 | 78 |
| PathPlannerBridge.java | 187 | 250 | 323 |
| DriveAssembly.java | 122 | 128 | 128 |
| ElevatorAssembly.java | 28 | 34 | 34 |

## 验收

macOS arm64，JDK 25，离线 Gradle。编译和 spotlessJavaCheck 通过。首轮选择 PathfindToPoseTest、FollowPathTest、RobotContainerTest、PathPlannerBridgeTest、DriveAssistTest 和 ElevatorResetTest，73 项全过。合并发车判断并把调度编号检查移入工厂后复跑前五类，65 项全过。上一版 CI 失败的电梯限流用例这次本机通过，无法据此判定上次失败原因。

覆盖漏配、空列表、预览锁定、重复调度、取消后不再写轮组及原生结果处理。单点配置 3 s，超过默认期限后仍可确认停稳。两条点列命令配置 0.25 s，到期未停稳就退出。途中停滞仍按 2 s 判断。

本轮 `./gradlew --offline --max-workers=1 :simAcceptance -Pscenario=场景名 -Pworld=practice -Dfrc.sim.vision.streams=false` 两项通过。日志在本机 `.trae/acceptance/`。

- pathfind-cancel（683e0714），另传 `-Dfrc.sim.pose=3.259,0.0215,180`，覆盖释放、手动接管、重试、锁定、断联、禁用和模式切换。
- pathfind-follow-cancel（7dea4beb），默认摆位，检查三桩路线预览、起步及禁用停车。

以下为此前的完整三桩与升降联动对照，本轮未重跑这两项。使用 `./gradlew :simAcceptance -Pscenario=场景名`，训练场默认摆位、种子 6766。每个版本每项各跑一次，保持原判据。改动版日志在本机 `.trae/acceptance/`，基线在其 `baseline-b9ff288/` 下。

| 场景 | 改动版 | 未改基线 |
| --- | --- | --- |
| pathfind-three-post | b3b216fa，第二点未通过。真值最靠近点时相距 1.41 cm，朝向差 19.58° | f7b4d653，同一判据未通过。最近相距 1.15 cm，朝向差 18.57° |
| pathfind-cycle | 057a9b35，交还底盘时融合位置距目标 4.36 mm，真值偏 19.41 cm | 089e0187，融合位置距目标 4.13 mm，真值偏 16.96 cm |

三桩要求真值与融合在同一拍都满足 10 cm、4° 和正向速度超过 0.10 m/s。两份日志都记录终点停车成功，但没有符合第二点的样本。改动版另记录 995 步溢出，基线为 0。升降联动要求交还后真值在 3 cm 内，两版都在进入停车确认前已经出现明显估计偏差，控制程序随后仍完成上升和下降。日志显示的 SUCCESS 不能替代真值验收。

这两类失败在基线可复现。样本不足以判定重构对偏差大小的影响或定位根因。保留原始日志和门槛，未调参。未运行全量构建、REPLAY 或实车，未修改供电接口、复位或仿真工况规则。
