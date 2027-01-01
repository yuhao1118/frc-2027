# 导航与仿真装配评审

基于 b9ff288，在 PR #50 待审。编译和选定测试通过。两个整车场景均未通过，未改基线也在相同判据失败。

## 从入口看改动

- Auto 和 Back 仍选择具体命令。三条命令各自实现 Command，在 run 内直接等待原生运动并计时。[PathPlannerBridge](../../src/main/java/frc/robot/pathplanning/PathPlannerBridge.java) 提供本车状态判据、点列构造和共用日志字段。路径约束、交接距离和停车等待期限都限于首次预览或运行前设置。清除预览后再设置会抛出异常。
- [PathfindToPose](../../src/main/java/frc/robot/commands/drive/PathfindToPose.java) 确认原生落点。[FollowPath](../../src/main/java/frc/robot/commands/drive/FollowPath.java) 核对所有必经点。[PathfindThenFollowPath](../../src/main/java/frc/robot/commands/drive/PathfindThenFollowPath.java) 先核对接入结果，仍按末点停车。停滞计时直接使用中断时的结果。删除跟随结束后与停车循环入口紧邻的重复许可检查。子命令最后一次写轮组时仍查许可，外层退出时仍停车。
- 多种起步错误同时存在时，统一按地图、目标、起点、速度、增益、许可的顺序报告首个原因。只有单点读取手动接管。单点和寻路接入各自清空并接收本次 MotionResult，优先报告接管（单点）和停滞，再记录 NO_ROUTE、INTERRUPTED 或未收到回调时的 NOT_STARTED。直接跟随无回调，调度失败仍记 UNSAFE。默认行为不变。withStopTimeout 只改变原生运动结束后的等待期限，超时退出，未追加跟随。
- [RobotContainer.create](../../src/main/java/frc/robot/RobotContainer.java) 接收装配模块借出的模拟端，底盘与电梯的 Built 不再暴露 IO。只有 SIM 创建端口。实车、回放的设备选择及退出关闭顺序保持原样。
- [新机构](../../docs/reference/module-template.md)与[根图](../../docs/reference/superstructure-template.md)直接引用电梯和测试，替代三个独立的伪代码模板。新流程可以跟踪同拍请求，调整限流或复位参数仍从各机构配置进入。

## 验收

macOS arm64，JDK 25。执行 `./gradlew --offline --max-workers=2 :spotlessJavaCheck :compileJava :test`，通过 `--tests` 选择下列 7 个测试类。格式检查、主程序与测试编译通过，最终一次运行 3 秒，75 项全部通过，无跳过。

| 入口 | 用例数 | 主要检查 |
| --- | ---: | --- |
| PathfindToPoseTest、FollowPathTest | 25 | 原生落点、连续交接、无路、失准、停滞、停车与取消 |
| RobotContainerTest | 26 | Back、手动接管、禁用和模式切换 |
| SimHardwareTest、SuperstructureTest | 14 | 设备装配、请求交接和退出 |
| PowerManagerTest、PowerDistributionSimTest | 10 | 供电与仿真回归 |

单点将停车上限延长到 3 s，超过默认期限后仍能确认停稳，期间没有非零轮组请求。两条点列命令的停车上限缩短到 0.25 s，在期限前仍运行，到期未停稳就退出。另查非法值、预览及运行后的配置锁定。首次测试从首点直接跳到末点，漏掉寻路接入后点列跟随器交接的一拍。补齐传感器输入后通过。错误字符串按源码核对，未另录故障日志。

以下整车证据来自调整回调归属前的改动与基线对照。本轮未重跑 SIM。使用 `./gradlew :simAcceptance -Pscenario=场景名`，训练场默认摆位、种子 6766。每个版本每项各跑一次，保持原判据。改动版日志在本机 `.trae/acceptance/`，基线在其 `baseline-b9ff288/` 下。

| 场景 | 改动版 | 未改基线 |
| --- | --- | --- |
| pathfind-three-post | b3b216fa，第二点未通过。真值最靠近点时相距 1.41 cm，朝向差 19.58° | f7b4d653，同一判据未通过。最近相距 1.15 cm，朝向差 18.57° |
| pathfind-cycle | 057a9b35，交还底盘时融合位置距目标 4.36 mm，真值偏 19.41 cm | 089e0187，融合位置距目标 4.13 mm，真值偏 16.96 cm |

三桩要求真值与融合在同一拍都满足 10 cm、4° 和正向速度超过 0.10 m/s。两份日志都记录终点停车成功，但没有符合第二点的样本。改动版另记录 995 步溢出，基线为 0。升降联动要求交还后真值在 3 cm 内，两版都在进入停车确认前已经出现明显估计偏差，控制程序随后仍完成上升和下降。日志显示的 SUCCESS 不能替代真值验收。

这两类失败在基线可复现。样本不足以判定重构对偏差大小的影响或定位根因。保留原始日志和门槛，未调参。未运行全量构建、REPLAY 或实车，未修改供电接口、复位或仿真工况规则。
