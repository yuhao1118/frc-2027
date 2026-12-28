# 哪些功能可以在实车开启

[方法索引](../plan.md#方法索引) · [验证](../test-plan.md) · [本轮前的设计对照](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/specs/20261227-code-readability/examples/DriveResponse.md)

原先的实车排除项、生成文件和独立仿真入口见[逐项清单](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/specs/20261227-code-readability/examples/DriveResponse.md#这次发现什么)。[r14 报告](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/specs/20261227-code-readability/report.md)有代码、编译与 SIM 核对。本轮实测见 [r17 报告](../report.md)。

| 入口 | 现在的边界 |
| --- | --- |
| 两个 Practice Auto、Back | 真实车型与 SIM 使用同一套目标、几何约束、定位检查、跟随、急停和取消处理。练习入口保留练习站约束 |
| 三桩调试 | 选择 `practice-three-post` 后，使用 [TunableDouble](TunableDouble.md)。没有专门的电流输出模式或试调菜单 |
| Utility | 实车和 SIM 都是 12 项，轮径 1 项、SysId 8 项、响应 3 项。场地不满足某项试验要求时不得启动该动作 |
| SIM 环境 | 物理世界、真值、脚本化驾驶输入和模拟设备仅在桌面。控制决策不读真值 |
| REPLAY | 仅读日志中的原始输入，恢复本次菜单、目标与参数。没有实体硬件写入或在线搜索 |

## 三项响应怎样进入实车

[DriveResponse](../../../src/main/java/frc/robot/commands/drive/DriveResponse.java) 负责一次调车。选择对应 Utility，先查完整练习图、定位、静止和走廊，运行期间使用八台电机的实测状态，退出一律停车。

| 看哪一个动作 | 继续保留的原始条件 |
| --- | --- |
| 定角 | 依次 0、15、−15、0、60、0、−60、0°，位移不超过 0.10 m，各步到位且停稳 0.15 s，12 s 超时 |
| 前进或后退 | 起步坐标系检查中线与两侧 0.15 m，行程 2 m，向前预留 0.35 m，反向预留 0.15 m。请求至多 1 m/s，横偏、倒滑、越程、实测速度与角速率继续拦截，8 s 超时 |
| 都要查 | 车头偏离起始角超过 8°、当前栅格不可行、丢定位、控制模式不符或反馈陈旧时不发下一拍目标 |

`Response/Result=FEEDBACK_FAULT` 时按顺序看 `RobotState/Pose/Precise`、`Healthy` 和 [32 路反馈](../../../docs/reference/logging.md#分轴反馈)。r14 的两次反向故障里，电机信号仍在更新，定位已经失效。`TorqueCurrentAmps` 是测量值，当前控制输出为双电压。

## 响应只读真正变化的量

**r16。** 原先 `run → step → Drive.closedLoopFeedbackReady → DriveIOInputs.closedLoopReady → feedbackValid` 将设备配置、静态发布频率、本拍采样和控制模式放在一起。只有响应命令每拍走这条链，普通寻路不走。本轮把每趟和每拍的判断分开，保留原 `runAngleSequence`、`driveStraight` 与 `onExit`，省去只负责调度一次的 `step()` 和字段 `startedAtSeconds`。

```java
@Override
public void run(Coroutine cycle) {
  start = state.getPose();
  double started = clock.getAsDouble();
  stableSince = Double.NaN;
  angleIndex = 0;
  result = "RUNNING";
  Logger.recordOutput("Response/Test", maneuver.name());
  Logger.recordOutput("Response/Result", result);
  Logger.recordOutput("Response/Start", start);
  Logger.recordOutput("Response/TargetMeters", DISTANCE_METERS * maneuver.travelSign);

  if (!state.precise() || !stationary() || !hasClearCorridor()) {
    result = "NOT_READY";
    return;
  }

  if (!drive.feedbackRatesReady()) {
    result = "FEEDBACK_FAULT";
    return;
  }

  while (true) {
    double now = clock.getAsDouble();
    double elapsed = now - started;
    Logger.recordOutput("Response/Elapsed", elapsed);

    if (!(elapsed >= 0 && elapsed < maneuver.timeoutSeconds)) {
      result = "TIMEOUT";
      return;
    }

    if (!drive.closedLoopFeedbackReady(now, elapsed >= .10)) {
      result = "FEEDBACK_FAULT";
      return;
    }

    var pose = state.getPose();
    var offset = pose.relativeTo(start);
    Logger.recordOutput("Response/TravelMeters", offset.getX());
    Logger.recordOutput("Response/LateralMeters", offset.getY());

    if (!(Math.abs(offset.getRotation().getDegrees()) <= 8)
        || !map.isCellFree(pose.getTranslation())) {
      result = "OUT_OF_BOUNDS";
      return;
    }

    boolean keepRunning =
        switch (maneuver) {
          case STEER -> runAngleSequence(offset, elapsed);
          case FORWARD, REVERSE -> driveStraight(offset, elapsed);
        };

    if (!keepRunning) {
      return;
    }

    cycle.yield();

    if (!state.precise()) {
      result = "FEEDBACK_FAULT";
      return;
    }
  }
}
```

- **装配时。** `configureSignals` 现已在总线优化后取一次 `getAppliedUpdateFrequency`。保留这一处，运行中只把不再修改的 `feedbackHz` 交给记录输入，不逐项抄写，不在回放访问硬件。撤掉 `readConfiguration`、`controllerSetup` 与 `setupVerified`。这会失去启动前核对增益的诊断，见[厂商源码](../research.md#底盘哪些值真的会变)。
- **每次开始。** `Drive.feedbackRatesReady` 调用 `DriveIOInputs.feedbackRatesReady`，只在启动时遍历记录的 32 路频率，扭矩电流、参考与误差至少 100 Hz，模式至少 50 Hz。不要再缓存一个 `verified` 状态。定角、前进和后退都先核练习场与摆位。首次先查精定位，未就绪记 `NOT_READY`。每次让出后先查是否失去精定位，失效立即停车并记 `FEEDBACK_FAULT`。若恢复时同时超时和失去定位，本版优先记录失去定位。
- **每拍。** `feedbackValid(now)` 留实际轮速与角度、扭矩电流、闭环参考和误差的有限性、逐路状态及信号年龄 −20 至 60 ms。`closedLoopReady` 在 0.10 s 后核 `VelocityVoltage / PositionVoltage` 及对应 FOC 变体。对时与样本年龄不同，轮径和定位各有独立数据依据。任一不满足，命令当拍退出，`onExit` 停车。取消单独记结果。正反向仍各跑一次，绝不自动折返。

## 实车与桌面怎样选图

r14 曾分别读取 `robotCourse` 和桌面课程，见[当时的验收](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/specs/20261227-code-readability/report.md#驾驶站菜单)。[r16 的统一入口](../plan.md#一次选图一次准备)撤掉短程选图。练习场仍可在实车跑单点、三桩和三项独立响应。年度地图同样列出两项练习。独立响应仍要求实际布置符合试验条件。原短程标签和终点停用，现场需要按新的完整练习路线核实场地净空，不能在旧短程区域直接启动全程。
