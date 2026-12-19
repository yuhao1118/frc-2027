// 标定自动的速度限制、过点门容差与跟随器调参。
// 数值采用 SI 单位，不保存共享控制器或命令状态。
package frc.robot.pathplanning;

import frc.robot.pathplanning.GatedTrajectoryFollower.GateConfig;
import frc.robot.pathplanning.GatedTrajectoryFollower.Tolerance;
import frc.robot.pathplanning.GatedTrajectoryFollower.Tuning;
import frc.robot.subsystems.drive.Drive;
import java.util.List;

/** SI 单位标定路线限制与过点跟随调参；不保存共享控制器或可变命令实例。 */
public final class TrajectoryConstants {
  private TrajectoryConstants() {}

  public static final double MAX_VELOCITY_METERS_PER_SECOND = 3;
  public static final double MAX_ACCELERATION_METERS_PER_SECOND_SQUARED = 3;
  public static final double SETTLE_TIMEOUT_SECONDS = 1;

  // 过点门控参数。
  public static final double PASS_TOLERANCE_METERS = 0.10;
  public static final double SETTLE_POSITION_METERS = 0.03;
  public static final double SETTLE_ANGLE_RADIANS = Math.toRadians(1.5);
  public static final double SETTLE_SPEED_METERS_PER_SECOND = 0.10;
  public static final double SETTLE_OMEGA_RADIANS_PER_SECOND = 0.12;
  public static final double SETTLE_STABLE_SECONDS = 0.10;
  public static final double ADVANCE_WINDOW_SECONDS = 0.30;
  public static final double SWEEP_MAX_STEP_METERS = 0.5;
  public static final double GATE_CORRECTION_TIMEOUT_SECONDS = 2.0;

  // 仅用于已确认净空的受阻练习。实测运动和轨迹都用 m/s，角度用 rad。
  public static final double RECOVERY_MIN_SPEED = .6;
  public static final double RECOVERY_MAX_STALLED_SPEED = .18;
  public static final double RECOVERY_SPEED_RATIO = .25;
  public static final double RECOVERY_MIN_LAG_METERS = .12;
  public static final double RECOVERY_MAX_DRIFT_METERS = .04;
  public static final double RECOVERY_GATE_CLEARANCE_METERS = .35;
  public static final double RECOVERY_CONFIRM_SECONDS = .18;
  public static final double RECOVERY_MAX_SAMPLE_GAP_SECONDS = .05;
  public static final double RECOVERY_PAUSE_SECONDS = .15;
  public static final double RECOVERY_RETRY_SPEED = .45;
  public static final double RECOVERY_MAX_DISTANCE_METERS = .60;
  public static final double RECOVERY_MAX_LATERAL_METERS = .12;
  public static final double RECOVERY_MAX_HEADING_RADIANS = Math.toRadians(15);
  public static final double RECOVERY_RESUME_DISTANCE_METERS = .08;
  public static final double RECOVERY_PROGRESS_METERS = .04;
  public static final double RECOVERY_PROGRESS_SECONDS = .5;
  public static final double RECOVERY_TIMEOUT_SECONDS = 1.5;

  /** 标定路线门容差：无逐点覆盖，pass/settle 均用默认；末端自动补 settle。 */
  public static GateConfig gateConfig() {
    return new GateConfig(
        List.of(),
        List.of(),
        Tolerance.pass(PASS_TOLERANCE_METERS),
        Tolerance.settle(
            SETTLE_POSITION_METERS,
            SETTLE_ANGLE_RADIANS,
            SETTLE_SPEED_METERS_PER_SECOND,
            SETTLE_OMEGA_RADIANS_PER_SECOND,
            SETTLE_STABLE_SECONDS));
  }

  /** 跟随器调参：增益沿用 Drive 示例值，限速用标定路线限制。 */
  public static Tuning followerTuning() {
    return new Tuning(
        Drive.TRANSLATION_KP,
        Drive.HEADING_KP,
        MAX_VELOCITY_METERS_PER_SECOND,
        MAX_ACCELERATION_METERS_PER_SECOND_SQUARED,
        Drive.HEADING_ACCELERATION,
        ADVANCE_WINDOW_SECONDS,
        GATE_CORRECTION_TIMEOUT_SECONDS,
        SWEEP_MAX_STEP_METERS);
  }
}
