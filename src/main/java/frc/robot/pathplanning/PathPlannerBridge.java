// 用本车模型和本趟增益创建 PathPlanner 跟随器。
// 三种追点命令共用同一份底盘和场地。每趟的目标、搜索、跟随和停车由命令负责。
package frc.robot.pathplanning;

import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.PathFollowerGains;
import com.pathplanner.lib.controllers.PathEvents;
import com.pathplanner.lib.controllers.PathFollower;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import frc.robot.Constants;
import frc.robot.field.FieldNavigationGrid;
import frc.robot.robotstate.PoseState;
import frc.robot.subsystems.drive.Drive;
import java.util.Optional;
import java.util.function.Predicate;
import org.littletonrobotics.junction.Logger;
import org.wpilib.fields.Field;
import org.wpilib.tunable.TunableDouble;
import org.wpilib.tunable.Tunables;

public final class PathPlannerBridge implements AutoCloseable {
  // 转弯时要同时改变轮速与舵角。仿真绕障用保守制动预算，实车待复核。
  private static final double FOLLOWER_BRAKING_MPS2 = 4.0;
  private final Drive drive;
  private final PoseState poseState;
  private final Field field;
  private final FieldNavigationGrid grid;
  private final PathConstraints limits;
  private final TunableDouble translationKp = Tunables.addDouble("Pathfinding/KpXy", 5);
  private final TunableDouble headingKp = Tunables.addDouble("Pathfinding/KpHeading", 5);

  public PathPlannerBridge(
      Drive drive, PoseState poseState, Field field, FieldNavigationGrid grid) {
    this.drive = drive;
    this.poseState = poseState;
    this.field = field;
    this.grid = grid;
    limits = navigationLimits(drive);
  }

  public Drive drive() {
    return drive;
  }

  public PoseState poseState() {
    return poseState;
  }

  public Field field() {
    return field;
  }

  public FieldNavigationGrid grid() {
    return grid;
  }

  public PathConstraints limits() {
    return limits;
  }

  public PathConstraints limitsAtSpeed(double metersPerSecond) {
    if (!Double.isFinite(metersPerSecond) || metersPerSecond <= 0) {
      throw new IllegalArgumentException("Speed limit must be finite and positive");
    }
    return new PathConstraints(
        Math.min(limits.maxVelocityMPS(), metersPerSecond),
        limits.maxAngularVelocityRadPerSec(),
        limits.maxAngularAccelerationRadPerSecSq());
  }

  /** 单轴上限由轮速、地面摩擦和轮力共同决定。组合运动仍由轮组生成器约束。 */
  private static PathConstraints navigationLimits(Drive drive) {
    var model = drive.driveModel();
    var config = drive.robotConfig();
    var module = config.moduleConfig;
    double torque = module.driveMotor.getTorque(module.driveCurrentLimit) - module.torqueLoss;
    double force = Math.min(config.maxTorqueFriction, torque) / module.wheelRadiusMeters;
    double speed = Math.min(model.maxVelocity(), module.maxDriveVelocityMPS);
    double omega = model.maxOmega();
    double moment = 0;
    for (double radius : config.modulePivotDistance) {
      omega = Math.min(omega, module.maxDriveVelocityMPS / radius);
      moment += force * radius;
    }
    return new PathConstraints(speed, omega, moment / config.MOI);
  }

  /** 命令只在启动时取一次。调参输入由 AdvantageKit 原生 Tunable 后端记录和恢复。 */
  public Optional<PathFollowerGains> followerGains() {
    double xy = translationKp.get();
    double heading = headingKp.get();
    Logger.recordOutput("Pathfinding/KpXy", xy);
    Logger.recordOutput("Pathfinding/KpHeading", heading);
    if (!(xy > 0 && heading > 0 && Double.isFinite(xy) && Double.isFinite(heading))) {
      return Optional.empty();
    }
    return Optional.of(
        new PathFollowerGains(
            new PIDConstants(xy, 0, 0),
            PathFollowerGains.DEFAULT.crossTrack(),
            new PIDConstants(heading, 0, 0)));
  }

  /** 三种追点命令共用本车实测初态、制动能力和轮组参数。路径、条件与事件由调用者决定。 */
  public PathFollower newFollower(
      PathPlannerPath path,
      PathFollowerGains gains,
      Predicate<String> condition,
      PathEvents events) {
    var robotConfig = drive.robotConfig();
    return new PathFollower(
        path,
        poseState.getPose(),
        poseState.getVelocity(),
        condition,
        events,
        gains,
        Constants.LOOP_PERIOD_SECONDS,
        Math.min(FOLLOWER_BRAKING_MPS2, robotConfig.maxBrakingAcceleration()),
        robotConfig.moduleConfig,
        drive.driveModel().maxSteerRate());
  }

  public PathFollower newFollower(PathPlannerPath path, PathFollowerGains gains) {
    return newFollower(path, gains, ignored -> false, new PathEvents(ignored -> {}));
  }

  @Override
  public void close() {
    translationKp.close();
    headingKp.close();
  }
}
