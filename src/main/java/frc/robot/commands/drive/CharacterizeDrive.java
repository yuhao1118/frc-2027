// 在限定期限内执行底盘电压辨识并记录实际传感器数据。
// 命令拥有 Drive 资源，取消、禁用或结束时停止输出。
package frc.robot.commands.drive;

import frc.robot.robotstate.PoseState;
import frc.robot.subsystems.drive.Drive;
import java.util.Set;
import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Mechanism;

/** 有期限的 SysId 电压测试；实际电压、电流与位置全部来自记录的 IO 输入。 */
public final class CharacterizeDrive implements Command {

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
  private final PoseState poseState;
  private final DoubleSupplier clock;
  private final Options options;

  private double started;
  private String result;

  public CharacterizeDrive(
      Drive drive, PoseState poseState, DoubleSupplier clock, Options options) {
    this.drive = drive;
    this.poseState = poseState;
    this.clock = clock;
    this.options = options;
  }

  @Override
  public void run(Coroutine coroutine) {
    started = clock.getAsDouble();
    result = "RUNNING";
    Logger.recordOutput("SysId/Result", result);
    while (step()) {
      coroutine.yield();
    }
  }

  /** 推进一个周期的电压请求；返回 false 表示辨识已结束。 */
  private boolean step() {
    if (!poseState.healthy()) {
      result = "FAULT";
      drive.stop();
      return false;
    }
    double elapsed = clock.getAsDouble() - started;
    Logger.recordOutput("SysId/State", options.logState());
    Logger.recordOutput("SysId/Elapsed", elapsed);
    if (elapsed >= options.duration()) {
      result = "COMPLETE";
      return false;
    }
    drive.characterize(options.voltage(elapsed), options.axis() == Options.Axis.STEER);
    return true;
  }

  @Override
  public void onExit() {
    drive.stop();
    Logger.recordOutput("SysId/State", "none");
    Logger.recordOutput("SysId/RequestedVolts", 0.);
    Logger.recordOutput("SysId/Result", result);
  }

  // 被取消时覆盖结果；onExit 先于 onCancel 执行，这里最后写入结果。
  @Override
  public void onCancel() {
    result = "CANCELLED";
    Logger.recordOutput("SysId/Result", result);
  }

  String result() {
    return result;
  }

  @Override
  public Set<Mechanism> requirements() {
    return Set.of(drive);
  }

  @Override
  public String name() {
    return "CharacterizeDrive";
  }
}
