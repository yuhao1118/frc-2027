// 用本车模型和本趟增益创建 PathPlanner 跟随器。
// 三种追点命令共用同一份底盘和场地。每趟的目标、搜索、跟随和停车由命令负责。
package frc.robot.pathplanning;

import com.pathplanner.lib.commandsv3.AutoBindings;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.PathFollowerGains;
import com.pathplanner.lib.controllers.PathFollower;
import com.pathplanner.lib.path.PathBuilder;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.path.PathPlannerPath.DistanceTransition;
import com.pathplanner.lib.path.PathPlannerPath.EndTolerance;
import com.pathplanner.lib.path.PathPlannerPath.PathNode;
import frc.robot.Constants;
import frc.robot.field.FieldNavigationGrid;
import frc.robot.robotstate.PoseState;
import frc.robot.subsystems.drive.Drive;
import java.util.List;
import java.util.Optional;
import org.littletonrobotics.junction.Logger;
import org.wpilib.fields.Field;
import org.wpilib.tunable.TunableDouble;
import org.wpilib.tunable.Tunables;

public final class PathPlannerBridge implements AutoCloseable {
  public static final String AT_WAYPOINT = "atWaypoint";
  public static final EndTolerance FOLLOWER_TOLERANCE = new EndTolerance(.005, Math.toRadians(1.5));

  // 转弯时要同时改变轮速与舵角。仿真绕障用保守制动预算，实车待复核。
  private static final double FOLLOWER_BRAKING_MPS2 = 4.0;
  private final AutoBindings noEvents = new AutoBindings();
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

  public PathConstraints pathConstraints() {
    return limits;
  }

  /** 只指定平移上限时，沿用本车的角速度和角加速度。 */
  public PathConstraints pathConstraints(double metersPerSecond) {
    if (metersPerSecond <= 0 || !Double.isFinite(metersPerSecond)) {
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
    boolean validXY = xy > 0 && Double.isFinite(xy);
    boolean validHeading = heading > 0 && Double.isFinite(heading);
    if (!validXY || !validHeading) {
      return Optional.empty();
    }
    return Optional.of(
        new PathFollowerGains(
            new PIDConstants(xy, 0, 0),
            PathFollowerGains.DEFAULT.crossTrack(),
            new PIDConstants(heading, 0, 0)));
  }

  /** 各次搜索的节点编号从零开始。按到访次序区分同一位置，直接追加到原生图。 */
  public static PathBuilder appendSegment(
      PathBuilder path,
      List<PathNode> nodes,
      int visit,
      PathConstraints constraints,
      DistanceTransition handoff) {
    // 相邻段共用一个端点。原地转向只有一个节点，仍要保留它。
    int first = Math.min(1, nodes.size() - 1);
    for (int i = first; i < nodes.size(); i++) {
      var point = nodes.get(i);
      PathNode node;
      if (i == nodes.size() - 1) {
        node =
            new PathNode("visit-" + visit, point.waypoint(), FOLLOWER_TOLERANCE)
                .withConstraints(constraints);
      } else {
        String corner = "corner-" + visit + "-" + i;
        node = new PathNode(corner, point.waypoint(), point.endTolerance());
      }

      if (path == null) {
        path = PathPlannerPath.startAt(node);
        continue;
      }
      path.withWaypoint(node);
      // 条件属于刚连上的边。只有离开上一个必经点才要检查实测到位。
      if (i == first) {
        path.withCondition(AT_WAYPOINT);
      } else if (handoff != null) {
        path.withHandoffDistance(handoff.meters());
      }
    }
    return path;
  }

  /** 三种追点命令共用本车实测初态、制动能力和轮组参数。路径、条件与事件由调用者决定。 */
  public PathFollower newFollower(
      PathPlannerPath path, PathFollowerGains gains, AutoBindings bindings) {
    var robotConfig = drive.robotConfig();
    return new PathFollower(
        path,
        poseState.getPose(),
        poseState.getVelocity(),
        bindings::condition,
        bindings.pathEvents(),
        gains,
        Constants.LOOP_PERIOD_SECONDS,
        Math.min(FOLLOWER_BRAKING_MPS2, robotConfig.maxBrakingAcceleration()),
        robotConfig.moduleConfig,
        drive.driveModel().maxSteerRate());
  }

  public PathFollower newFollower(PathPlannerPath path, PathFollowerGains gains) {
    return newFollower(path, gains, noEvents);
  }

  @Override
  public void close() {
    translationKp.close();
    headingKp.close();
  }
}
