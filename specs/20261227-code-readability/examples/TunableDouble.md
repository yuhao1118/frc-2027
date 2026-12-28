# 三种命令共用的原生调参通道

## 在现场读哪几个数

机器人程序启动后，原生 `/Tunables/Pathfinding/KpXy` 和 `/Tunables/Pathfinding/KpHeading` 默认各为 5。预览只供核对目标和门序。机器人启动后按[日志说明](../../../docs/reference/logging.md#动态寻路)分开读两组值。

| 字段前缀 | 说明 |
| --- | --- |
| `Pathfinding/Feedback` | 本次启动读取的输入，回放也从这里恢复 |
| `RealOutputs/Pathfinding` | `KpXy` 和 `KpHeading` 在开始跟随前为零，跟随时记录实际采用值 |

## 从启动到采用

直接对位、单点和多点共用同一组键。[切换菜单](PracticeAuto.md)时保持当前值。整车关闭时移除注册，回放只恢复输入。[PoseController.start](../../../src/main/java/frc/robot/pathplanning/follower/PoseController.java) 在整趟启动时读取并记录一次。任一输入非正或非有限则拒绝本次发车。原生控制器采用这对数值，停车续段不重读。建轨和进度仍依赖 [TrajectoryConfig](../../../src/main/java/frc/robot/pathplanning/input/TrajectoryConfig.java) 的标称值。
