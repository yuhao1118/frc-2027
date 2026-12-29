// 绝对编码器复位：读绝对编码器，把当前位置写入电机的位置读数。读失败时下个周期重试，不会超时。
// 设备访问通过 PositionReset.Device 和这里的 Encoder 接口，两者都由机构的真实 IO 实现，不依赖厂商。
package frc.robot.lib.hardware.reset;

/** 绝对编码器复位。 */
public final class AbsoluteEncoderReset implements PositionReset {
  /** 参数：encoderToMechanismRatio 是编码器转一圈对应的机构行程（和 position() 同单位），offsetRotations 是限位处的编码器读数。 */
  public record Config(double encoderToMechanismRatio, double offsetRotations) {}

  /** 绝对编码器的读取，由机构的真实 IO 实现。 */
  public interface Encoder {
    /** 刷新编码器读数，成功返回 true。 */
    boolean refresh();

    /** 编码器读数，单位是圈。 */
    double positionRotations();
  }

  private final Device device;
  private final Encoder encoder;
  private final Config config;
  private boolean initialized;

  public AbsoluteEncoderReset(Device device, Encoder encoder, Config config) {
    this.device = device;
    this.encoder = encoder;
    this.config = config;
  }

  /** 每个周期调用一次，直到写入成功。 */
  @Override
  public void update() {
    if (initialized || !encoder.refresh()) {
      // 已完成，或者这次刷新失败：后者下个周期重试。
      return;
    }

    double mechanismPosition =
        wrapToHalfTurn(encoder.positionRotations() - config.offsetRotations())
            * config.encoderToMechanismRatio();
    initialized = device.setPosition(mechanismPosition);
  }

  /** 写入的零点不依赖输出，不需要中止。 */
  @Override
  public void cancel() {}

  @Override
  public boolean isInitialized() {
    return initialized;
  }

  @Override
  public boolean isTimedOut() {
    return false;
  }

  // 绝对编码器只有一圈的量程：读数减偏置后规范到 ±0.5 圈。
  private static double wrapToHalfTurn(double rotations) {
    double wrapped = rotations;

    while (wrapped < -0.5) {
      wrapped += 1.0;
    }

    while (wrapped > 0.5) {
      wrapped -= 1.0;
    }

    return wrapped;
  }
}
