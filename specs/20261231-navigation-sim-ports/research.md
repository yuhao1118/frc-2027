# 取舍依据

沿用[原生路径调研](../20261230-native-pathplanner/research.md)中记录的 254（ae1aa58，PathfindingAutoAlignCommand）按任务选命令、1678（413a90e，cmdWithAccuracy）限时确认、2910（1b9e161，followThenScore）分开导航和机构条件的结论。保留工程现用 dev-1437，不移植其他赛季的轨迹层。

本仓 b9ff288 的 PathPlannerBridge.createCommands 在输出时再查许可，防止外层取消后子命令覆盖停车。DrivePoseEstimator 发布的 precise 只组合里程计健康与场地确认。VisionAssembly.Built 已把控制对象和模拟端分开。ElevatorGraph.leaveMove 与 ElevatorContext.leaveMove 处理同拍请求，旧流程模板无条件提交会漏掉这一点。

WPILib Commands v3 中，Coroutine.await(Command) 的 ForkResult.successful() 说明调度请求是否被接受。已调度时，等待结束后仍要看原生运动结果。调度器的 runId 区分同一个命令的不同执行。创建工厂时保存外层命令及其 runId，写轮组前再比对，取消或重启后拒绝旧请求。dev-1437 的 MotionResult.Status 包含 REACHED、NO_ROUTE 和 INTERRUPTED。直接跟随没有回调，单点和寻路接入有回调。

[原生末点判断](https://github.com/mjansen4857/pathplanner/blob/404adf9b00f75e2d989228d23501eb82675a832a/pathplannerlib/core/src/main/java/com/pathplanner/lib/controllers/PathFollower.java#L518-L523) 只看位置和航向。原生结束后保留零速请求，用实测速度、位置与航向确认停车。滑出容差的情况先等实车验证，再决定是否需要追点或调整原生库。
