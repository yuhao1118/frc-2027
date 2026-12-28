# 两项练习各自预览和调度

## 菜单和 Back 分别怎么接入

[FieldConstants.GOAL](../../../src/main/java/frc/robot/field/FieldConstants.java) 是当季停车框 (15.2, 4, 0°)。训练场暂作当季用。换地图只换通行依据。

- [单点 Auto](../../../src/main/java/frc/robot/opmode/auto/PracticeNavigateToGoalOpMode.java) 直接创建 `new PathfindToPose(pathfinding, NAME, FieldConstants.GOAL, pathfinding::canRunPracticeAuto)`。
- [Back](../../../src/main/java/frc/robot/controls/ControlBindings.java) 给同一命令传 `FieldConstants.GOAL`、`pathfinding::blueAlliance` 和驾驶员输入。松开、断连、锁轮或其他操作接管都会让出底盘。
- [上层装配](../../../src/main/java/frc/robot/PathfindingAssembly.java) 让练习 Auto 只在蓝方且未接入 FMS 时运行。命令每次恢复都检查上层许可、精定位和急停。接近墙角等已知净空的对位由调用者显式选择 `DirectDriveToPose`。

选中时只显示任务和目标。启动时先由 `super.start()` 安排根图，再由调度器运行命令。此时核对实际地图、定位、站点和静止条件，记录 `Ready`。车停在正确起点也可能因远端某道门被占用而立即退出。

## 走一次三桩

[三桩 Auto](../../../src/main/java/frc/robot/opmode/auto/PracticeThreePostOpMode.java) 从 Choreo 读取门序。有软桩时，按门到桩心的半径和相邻门确定方向。把门序、`grid::clearsPosts` 和练习许可传给 `PathfindThroughPoses`。没有练习桩的图仍然用栅格核对每个点。

选中时调用 `command.controller.enableTuning("ThreePost")`。离开时清除预览并关闭调参通道。具体增益和记录都在[控制器](TunableDouble.md)里。

## 菜单身份和取消

四图都由 WPILib 注解发布两项 Auto。选择无效编号会清除预览，切换模式会取消活动命令。取消拍必须停车，回放按源日志的菜单身份恢复。见[整车实测](../report.md#驾驶站入口实测)。

## 两趟谁来串

正赛入口在自己的 OpMode 组织多趟、等待和分支。协程恢复时还要确认门已通过，处理超时、取消和机构拒绝。见[过门通知](GateEvents.md)。
