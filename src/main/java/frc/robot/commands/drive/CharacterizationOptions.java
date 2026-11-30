// 定义底盘辨识的模式、轴向、方向及相应电压规律。
// 用显式选项集中保存期限和输出配置，避免命令内重复判断。
package frc.robot.commands.drive;

/** 类型化测试选项；电压规律与期限按模式一次性定义。 */
public record CharacterizationOptions(Mode mode, Axis axis, Direction direction) {
  public enum Mode {
    QUASISTATIC("quasistatic", 8) {
      @Override
      public double voltage(double elapsed) {
        return Math.min(4, elapsed * .5);
      }
    },
    DYNAMIC("dynamic", 3) {
      @Override
      public double voltage(double elapsed) {
        return 4;
      }
    };

    private final String logName;
    private final double duration;

    Mode(String logName, double duration) {
      this.logName = logName;
      this.duration = duration;
    }

    public abstract double voltage(double elapsed);
  }

  public enum Axis {
    DRIVE,
    STEER
  }

  public enum Direction {
    FORWARD(1, "forward"),
    REVERSE(-1, "reverse");

    private final double sign;
    private final String logName;

    Direction(double sign, String logName) {
      this.sign = sign;
      this.logName = logName;
    }
  }

  public double voltage(double elapsed) {
    return direction.sign * mode.voltage(elapsed);
  }

  public double duration() {
    return mode.duration;
  }

  public String logState() {
    return mode.logName + "-" + direction.logName;
  }
}
