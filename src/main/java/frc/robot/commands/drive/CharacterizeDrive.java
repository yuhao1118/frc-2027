// 在限定期限内执行底盘电压辨识并记录实际传感器数据。
// 命令拥有 Drive 资源，取消、禁用或结束时停止输出。
package frc.robot.commands.drive;

import frc.robot.subsystems.drive.Drive;
import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.Command;

/** 有期限的 SysId 电压测试；实际电压、电流与位置全部来自记录的 IO 输入。 */
public final class CharacterizeDrive extends Command {

  /** 辨识模式、轴向与方向；电压规律与期限按模式一次定义。 */
  public record Options(Mode mode, Axis axis, Direction direction) {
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

  private final Drive drive;
  private final DoubleSupplier clock;
  private final Options options;

  private double started;
  private String result;

  public CharacterizeDrive(Drive drive, DoubleSupplier clock, Options options) {
    this.drive = drive;
    this.clock = clock;
    this.options = options;
    addRequirements(drive);
  }

  @Override
  public void initialize() {
    started = clock.getAsDouble();
    result = "RUNNING";
  }

  @Override
  public void execute() {
    if (!drive.localization().healthy()) {
      result = "FAULT";
      drive.stop();
      return;
    }
    double elapsed = clock.getAsDouble() - started;
    drive.characterize(options.voltage(elapsed), options.axis() == Options.Axis.STEER);
    Logger.recordOutput("SysId/State", options.logState());
    Logger.recordOutput("SysId/Elapsed", elapsed);
    if (elapsed >= options.duration()) {
      result = "COMPLETE";
    }
  }

  @Override
  public boolean isFinished() {
    return !"RUNNING".equals(result);
  }

  @Override
  public void end(boolean interrupted) {
    drive.stop();
    Logger.recordOutput("SysId/State", "none");
    String finalResult = result;
    if (interrupted) {
      finalResult = "CANCELLED";
    }
    Logger.recordOutput("SysId/Result", finalResult);
  }
}
