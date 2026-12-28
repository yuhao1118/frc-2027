# 三桩沿用原生调参通道

[方法索引](../plan.md#方法索引) · [验证](../test-plan.md) · [本轮前的设计对照](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/specs/20261227-code-readability/examples/TunableDouble.md)

[PracticeThreePostOpMode](../../../src/main/java/frc/robot/opmode/auto/PracticeThreePostOpMode.java) 持有两项参数。选择原来的 Auto，再由人启动。没有额外试验菜单、申请号、回执、Trial 或自动评分。原八处退役文件与迁移依据见[首轮清单](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/specs/20261227-code-readability/examples/TunableDouble.md#删除哪些文件改哪几行调用)。

## 在现场读哪几个数

| 参数 | 写入与回显 | 启动时输入 | 跟随器实际采用 |
| --- | --- | --- | --- |
| 平移 P | `/Tunables/ThreePost/KpXy/tune` → 同目录 `value` | `/Pathfinding/Feedback/KpXy` | `/RealOutputs/Pathfinding/KpXy` |
| 航向 P | `/Tunables/ThreePost/KpHeading/tune` → 同目录 `value` | `/Pathfinding/Feedback/KpHeading` | `/RealOutputs/Pathfinding/KpHeading` |

1. 禁用时选择 `practice-three-post`。先核对两个初值。客户端按现场目标写其中一个或两个 double，等回显，启动后再撤发布端。没有默认值 ±5% 或每轮只能动一个轴的限制。
2. 人启动时，命令只读取一次本趟输入。改过值要求停用预览已连续就绪 0.10 秒。这个计时反映预览状态，不代表网络已收到目标值。
3. 先看 `Feedback`，再看跟随期间的 `KpXy / KpHeading`，最后对照净距、误差、角度与停车。启动等路阶段的零值不能当成最终采用值。回退时写回原值并确认回显。

## 从启动到采用

```java
@Override
protected Optional<Gains> readFeedback() {
  if (Constants.MODE != Mode.REPLAY) {
    if (xy != null) {
      inputs.kpXy = xy.get();
    }

    if (heading != null) {
      inputs.kpHeading = heading.get();
    }
  }

  Logger.processInputs("Pathfinding/Feedback", inputs);

  if (!validGain(inputs.kpXy) || !validGain(inputs.kpHeading)) {
    return Optional.empty();
  }

  var gains = new Gains(inputs.kpXy, inputs.kpHeading);

  if (gains.equals(defaults)) {
    return Optional.of(defaults);
  }

  // 改过反馈时，只有停用预览连续合格才采用本次组合。
  double now = container.now().getAsDouble();

  if (now >= readySince + TrajectoryConfig.SETTLE_STABLE_SECONDS) {
    return Optional.of(gains);
  }

  return Optional.empty();
}
```

- `Logger.processInputs` 在数值有效性判断之前运行。负值会被记录并拒绝出发，没有静默改成默认值。回放缺少所需输入或字段类型错误也不能代入默认值。
- `PathfindToPose.run` 把本趟反馈交给跟随器，停车后重建仍沿用相同组合。平移和航向只作用于 [TrajectoryVelocity](../../../src/main/java/frc/robot/pathplanning/follower/TrajectoryVelocity.java) 的误差项。轨迹、门限、进度和物理限幅沿用原来依据。
- 关闭入口撤销本次成功发布的通道。实车与 SIM 走同一个读取过程。REPLAY 不发布 Tunable，直接从原始日志恢复本次输入。见[本次实测](../report.md#在线调参与回退)。
