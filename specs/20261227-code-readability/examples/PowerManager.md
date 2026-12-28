# 电压恢复和保护降级

[返回方法索引](../plan.md#方法索引) · [逐拍判据](../test-plan.md#逐拍对照) · r10 已实施，r14 保持此逻辑

## 配电和整车

**配电保护也要在方法内部读出优先级。** [原 evaluate](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/java/frc/robot/subsystems/power/PowerManager.java#L111) 有一条容易漏看的规则，电压恢复但电机缺测时不能开始降级恢复。只改方法名与调用处，保留原有三个 Hold、一份保护状态和判断顺序。

<details>
<summary>展开改造前的原码 · PowerManager.evaluate 全方法</summary>

```java
private void evaluate(double now) {
  if (now < lastTime) {
    conserve.reset();
    overload.reset();
    recovery.reset();
  }
  lastTime = now;
  if (!Double.isFinite(voltage) || voltage <= 0) {
    enterCritical("NO_VOLTAGE");
  } else if (voltage < PowerConfig.CRITICAL_VOLTS) {
    enterCritical("LOW_VOLTAGE");
  } else if (protection != PowerProfile.NORMAL && healthy()) {
    conserve.reset();
    overload.reset();
    if (recovery.update(true, now)) recoverOneLevel(now);
  } else {
    recovery.reset();
    if (protection != PowerProfile.CRITICAL) checkConservation(now);
  }
}
```

</details>

```java
private void updateProtection(double now) {
  if (now < lastTime) {
    conserve.reset();
    overload.reset();
    recovery.reset();
  }
  lastTime = now;
  if (!Double.isFinite(voltage) || voltage <= 0) {
    enterCritical("NO_VOLTAGE");
  } else if (voltage < PowerConfig.CRITICAL_VOLTS) {
    enterCritical("LOW_VOLTAGE");
  } else if (protection != PowerProfile.NORMAL && healthy()) {
    conserve.reset();
    overload.reset();
    if (recovery.update(true, now)) recoverOneLevel(now);
  } else {
    recovery.reset();
    if (protection != PowerProfile.CRITICAL) checkConservation(now);
  }
}
```

时间回退只清三个计时器，保留保护档位。`healthy` 仍要求电压严格高于恢复线、采样齐全且电流严格小于恢复线。`recoverOneLevel` 从严重退到节电的当拍开始下一段健康计时。这里没必要引入状态子类。

**配电用现有快照隔开调度前后。** `PowerManager.readInputs` 先做 `updateProtection(now)`（原 `evaluate`）。调度后 `publishState` 再看 `Superstructure.powerIntent` 中正在执行的请求，保护优先。机构只读 `PowerState`，相应 Config 选每台上限，`TalonFXLimitWriter` 收到回执才能确认。按键仍按着但上升动作已结束，优先级就应消失。若把档位和设备确认合成一个状态，通信失败时将无法解释实际是否执行。保留现有写入线程与重同步，不设全局设备注册表。

<details>
<summary>展开改造前的原码 · PowerManager 在调度前采集，调度后发布，保留两个入口</summary>

```java
public void readInputs() {
  motors = new Load(0, 0, 0);
  for (var source : sources) {
    motors = motors.plus(source.get());
  }
  io.updateInputs(inputs, motors.amps());
  Logger.processInputs("Power/Inputs", inputs);
  boolean useDistribution =
      inputs.connected && Double.isFinite(inputs.voltageVolts) && inputs.voltageVolts > 0;
  voltage = inputs.controllerVolts;
  if (useDistribution) voltage = inputs.voltageVolts;
  evaluate(clock.getAsDouble());
  offline.set(!useDistribution);
  limited.set(protection == PowerProfile.CONSERVE);
  severe.set(protection == PowerProfile.CRITICAL);
}

public void publishState() {
  var requested = intent.get();
  var profile = protection;
  if (protection == PowerProfile.NORMAL) profile = requested;
  boolean missing = !motors.complete();
  state.accept(new Snapshot(requested, profile, reason, voltage, motors, missing));
}
```

</details>

把上面的 `evaluate(clock.getAsDouble())` 换成 `updateProtection(clock.getAsDouble())`。当电梯上升动作结束，`intent.get()` 当拍能反映请求退出。若严重保护仍在，`Snapshot.intent` 和 `Snapshot.profile` 仍可不同。它们都不能替代设备写入回执。
