// 按物理时钟低速横移、横穿、斜推或追撞。动作只随物理时钟变化，不接收本车状态。
// 独立供电并对车轮施加转矩，车身运动和接触由同一个 MuJoCo 世界求解。
package combata.impact;

import org.frcsim.physics.SwerveChassis;
import org.frcsim.power.Battery;
import org.frcsim.swerve.ChassisSpec;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;

public final class ImpactCar {
  public enum Trial {
    AVOID(new Pose2d(1.55, -.05, Rotation2d.CCW_90DEG), 0, .8, new Translation2d(0, .8)),
    CROSSING(new Pose2d(-4.30, -.7, Rotation2d.CCW_90DEG), 1.4, 3.1, new Translation2d(0, 3)),
    DIAGONAL(
        new Pose2d(-6.65, -.62, Rotation2d.fromDegrees(70)), 2.8, 3.9, new Translation2d(1, 2.82)),
    SIDE(
        new Pose2d(2.059, 2.4215, Rotation2d.fromDegrees(-90)), 1.5, 2.6, new Translation2d(0, -3)),
    PUSH(new Pose2d(.759, -3.1285, Rotation2d.PI), 0, 1.6, new Translation2d(-3, 0));

    private final Pose2d start;
    private final double beginSeconds;
    private final double endSeconds;
    private final Translation2d velocity;

    Trial(Pose2d start, double beginSeconds, double endSeconds, Translation2d velocity) {
      this.start = start;
      this.beginSeconds = beginSeconds;
      this.endSeconds = endSeconds;
      this.velocity = velocity;
    }

    public Pose2d start() {
      return start;
    }

    private Translation2d request(double seconds) {
      if (seconds >= beginSeconds && seconds < endSeconds) {
        return velocity;
      }

      return Translation2d.ZERO;
    }
  }

  public record Frame(
      SwerveChassis.State car,
      double elapsedSeconds,
      Translation2d request,
      double acceleration,
      double wheelTorqueNm,
      Battery.State supply) {}

  private final SwerveChassis body;
  private final ImpactDrive drive;
  private final Trial trial;
  private double started = -1;
  private double elapsed = -1;
  private ImpactDrive.Output output;

  public ImpactCar(SwerveChassis body, ChassisSpec spec, Trial trial) {
    this.body = body;
    this.trial = trial;
    drive = new ImpactDrive(body, spec, Battery.Spec.agm(.015));
  }

  /** 停用后撤掉转矩，下次启动从零计时，保留实际车位和电量。 */
  public void apply(double time, boolean enabled, double step) {
    Translation2d request;

    if (enabled) {
      if (started < 0) {
        started = time;
      }

      // 原动作在每个 100 ms 边界切换，避免浮点累积导致晚一个物理步。
      elapsed = Math.floor((time - started + 1e-9) * 10) / 10;
      request = trial.request(elapsed);
    } else {
      started = -1;
      elapsed = -1;
      request = Translation2d.ZERO;
    }

    output = drive.drive(step, enabled, request.getX(), request.getY());
  }

  public Frame afterStep() {
    return new Frame(
        body.state(),
        elapsed,
        output.request(),
        output.acceleration(),
        output.wheelTorqueNm(),
        output.supply());
  }
}
