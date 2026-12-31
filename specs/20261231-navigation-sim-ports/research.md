# 取舍依据

沿用[原生路径调研](../20261230-native-pathplanner/research.md)中记录的 254（ae1aa58，PathfindingAutoAlignCommand）按任务选命令、1678（413a90e，cmdWithAccuracy）限时确认、2910（1b9e161，followThenScore）分开导航和机构条件的结论。保留工程现用 dev-1437，不移植其他赛季的轨迹层。

本仓 b9ff288 的 PathPlannerBridge.createCommands 在输出时再查许可，防止外层取消后子命令覆盖停车。DrivePoseEstimator 发布的 precise 只组合里程计健康与场地确认。VisionAssembly.Built 已把控制对象和模拟端分开。ElevatorGraph.leaveMove 与 ElevatorContext.leaveMove 处理同拍请求，旧流程模板无条件提交会漏掉这一点。

WPILib 2027.0.0-alpha-8 的 commandsv3-java 源码中，Coroutine.await(Command) 的 ForkResult.successful() 说明调度请求是否被接受。已调度时，等待结束后仍要看原生运动结果。dev-1437 的 MotionResult.Status 包含 REACHED、NO_ROUTE 和 INTERRUPTED。直接跟随没有回调，单点和寻路接入有回调。
