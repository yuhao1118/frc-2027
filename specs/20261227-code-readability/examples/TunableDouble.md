# 三桩沿用原生调参通道

[方法索引](../plan.md#方法索引) · [验证](../test-plan.md) · [本轮前的设计对照](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/specs/20261227-code-readability/examples/TunableDouble.md)

[PracticeThreePostOpMode](../../../src/main/java/frc/robot/opmode/auto/PracticeThreePostOpMode.java) 持有两项参数。选择原来的 Auto，再由人启动。没有额外试验菜单、申请号、回执、Trial 或自动评分。原八处退役文件与迁移依据见[首轮清单](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/specs/20261227-code-readability/examples/TunableDouble.md#删除哪些文件改哪几行调用)。

## 在现场读哪几个数

| 调整项 | 写入 NT | 启动输入 | 跟随开始后 |
| --- | --- | --- | --- |
| 平移 P | `/Tunables/ThreePost/KpXy` | `/Pathfinding/Feedback/KpXy` | `/RealOutputs/Pathfinding/KpXy` |
| 航向 P | `/Tunables/ThreePost/KpHeading` | `/Pathfinding/Feedback/KpHeading` | `/RealOutputs/Pathfinding/KpHeading` |

人选中 Auto，AI 写一个或两个有限正数。人启动后，查日志中实际采用的值。两轴独立更新，不能把客户端本地的显示值当作机器人读到的值。见[现场操作](../../../docs/guidance/tuning.md#三桩在线调参)和[实际回放](../report.md)。

## 从启动到采用

[上版入口](https://github.com/yuhao1118/frc-2027/blob/ae5e3ffca97e4ca0537e7f6f240eaecaeb99b170/src/main/java/frc/robot/opmode/auto/PracticeThreePostOpMode.java) 要跟进发布方法、预览时钟和返回可选增益的回调。现在选中三桩直接注册两个键。

```java
if (!Logger.hasReplaySource()) {
  var defaults = pathfinding.planner().config();
  xy = Tunables.addDouble(XY, defaults.kpXy());
  heading = Tunables.addDouble(HEADING, defaults.kpHeading());
}
```

启动时，框架根图照常启动，随后的三步是读值、交给命令、调度。AdvantageKit alpha-7 不恢复 WPILib 的 Tunable，保留一次 `processInputs`。两项原始输入的读写由 `@AutoLog` 生成。

```java
@Override
public void start() {
  super.start();

  // 原生 Tunable 不参与回放。只记录本次出发用的两个数，途中改值留给下次启动。
  if (!Logger.hasReplaySource()) {
    feedback.kpXy = xy.get();
    feedback.kpHeading = heading.get();
  }

  Logger.processInputs("Pathfinding/Feedback", feedback);
  command.setFeedback(feedback.kpXy, feedback.kpHeading);
  Scheduler.getDefault().schedule(command);
}
```

[执行命令](PathfindToPose.md#跟随时先处理这一拍)在发车时检查两个值有效，开始跟随才记录实际采用。停车续段沿用本趟增益。标称模型仍负责建轨与相位推进。
