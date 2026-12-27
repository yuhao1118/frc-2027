// 堵转复位：朝限位方向开环输出，电流和速度同时达到条件并保持一段时间后判定顶住，把限位处写入位置读数。
// 适用于行程两端有硬限位、没有绝对编码器的机构。设备访问全部通过 PositionReset.Device，不依赖厂商。
package frc.robot.lib.hardware.reset;

import org.wpilib.math.filter.Debouncer;
import org.wpilib.system.Timer;

/** 堵转复位：判定、计时和写入零点的逻辑都在这里，机构的真实 IO 只负责提供设备访问。 */
public final class LimitReset implements PositionReset {
  /** 参数，用机构自己的单位。 */
  public record Config(
      // 朝限位方向开环输出的电压。
      double volts,
      double currentThresholdAmps,
      double velocityThreshold,
      double debounceSeconds,
      double timeoutSeconds,
      // 限位处的位置：判定顶住后写进位置读数。
      double positionAtLimit,
      // 读数与限位处相差多少以内，算零点已经生效。
      double positionTolerance) {}

  private enum Phase {
    // 还没开始，或者被中止。
    IDLE,
    // 朝限位输出。
    DRIVING,
    // 已写入零点，等读数确认。
    CONFIRMING,
    DONE,
    TIMED_OUT
  }

  private final Device device;
  private final Config config;
  private final Debouncer stallDebouncer;
  private final Timer elapsed = new Timer();
  private Phase phase = Phase.IDLE;

  public LimitReset(Device device, Config config) {
    this.device = device;
    this.config = config;
    stallDebouncer = new Debouncer(config.debounceSeconds(), Debouncer.DebounceType.BOTH);
  }

  /** 每个周期调用一次。 */
  @Override
  public void update() {
    switch (phase) {
      case IDLE -> startDriving();
      case DRIVING -> drive();
      case CONFIRMING -> confirmZero();
      default -> {}
    }
  }

  /** 停止输出时调用：中止当前的复位，下一次 update() 重新开始。 */
  @Override
  public void cancel() {
    if (phase != Phase.DONE) {
      phase = Phase.IDLE;
    }
  }

  @Override
  public boolean isInitialized() {
    return phase == Phase.DONE;
  }

  @Override
  public boolean isTimedOut() {
    return phase == Phase.TIMED_OUT;
  }

  private void startDriving() {
    elapsed.restart();
    stallDebouncer.calculate(false);
    phase = Phase.DRIVING;
  }

  private void drive() {
    device.setVoltage(config.volts());

    // 顶住限位：电流达到阈值，并且速度降到阈值以下，持续去抖时间。
    boolean overCurrent = Math.abs(device.statorCurrentAmps()) >= config.currentThresholdAmps();
    boolean stoppedMoving = Math.abs(device.velocity()) <= config.velocityThreshold();
    boolean stalled = stallDebouncer.calculate(overCurrent && stoppedMoving);

    if (stalled) {
      // 把限位处写入位置读数并停止输出；读数确认后才算复位完成。
      device.setPosition(config.positionAtLimit());
      device.setVoltage(0);
      phase = Phase.CONFIRMING;
    } else if (elapsed.hasElapsed(config.timeoutSeconds())) {
      device.setVoltage(0);
      phase = Phase.TIMED_OUT;
    }
  }

  private void confirmZero() {
    // setPosition 生效有延迟，读数与限位处一致时位置才可信。
    boolean confirmed =
        Math.abs(device.position() - config.positionAtLimit()) < config.positionTolerance();

    if (confirmed) {
      phase = Phase.DONE;
    }
  }
}
