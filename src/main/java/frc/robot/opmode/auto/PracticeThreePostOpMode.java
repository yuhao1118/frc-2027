// 三桩练习在每个放线点同时检查位置、车头和行驶方向。重复到访使用不同节点。
// 方桩外侧的引导点只负责留出净空，交接由 PathPlanner 处理。
package frc.robot.opmode.auto;

import com.pathplanner.lib.commandsv3.AutoBindings;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.path.PathPlannerPath.EndTolerance;
import com.pathplanner.lib.path.PathPlannerPath.PathNode;
import com.pathplanner.lib.path.Waypoint;
import frc.robot.Robot;
import frc.robot.commands.drive.PathfindThroughPoses;
import frc.robot.field.FieldDefinition;
import frc.robot.opmode.RobotOpMode;
import frc.robot.robotstate.PoseState;
import org.wpilib.command3.Scheduler;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.opmode.Autonomous;

@Autonomous(name = PracticeThreePostOpMode.NAME)
public final class PracticeThreePostOpMode extends RobotOpMode {
  public static final String NAME = "practice-three-post";
  private static final EndTolerance VISIT = new EndTolerance(.08, Math.toRadians(1.2));
  private final PathfindThroughPoses command;

  public PracticeThreePostOpMode(Robot robot) {
    super(robot);
    var drive = container.drive();
    var state = container.poseState();
    var bindings = new AutoBindings(Scheduler.getDefault());
    var limits = drive.driveModel().navigationLimits(drive.robotConfig());
    var path = course(container.fieldDefinition(), state, bindings, limits);
    command =
        new PathfindThroughPoses(
                drive, state, container.navigationGrid(), path, bindings, container.now())
            .logAs(NAME)
            .onlyWhile(this::canRunPractice);
  }

  // 各场第一根软桩的位置。其余两根沿场地 -X 每隔 2 m 放置。
  static PathPlannerPath course(
      FieldDefinition field, PoseState state, AutoBindings bindings, PathConstraints limits) {
    var post =
        switch (field) {
          case PRACTICE -> new Translation2d(6.259, -.9785);
          case CRESCENDO -> new Translation2d(6.2705, -.8945);
          case REEFSCAPE -> new Translation2d(6.774, -.974);
          case REBUILT -> new Translation2d(6.2705, -.9655);
        };
    var visits =
        new Pose2d[] {
          new Pose2d(.92, 0, Rotation2d.fromDegrees(-90)),
          new Pose2d(0, -1, Rotation2d.PI),
          new Pose2d(-1, 0, Rotation2d.fromDegrees(90)),
          new Pose2d(-2, 1, Rotation2d.PI),
          new Pose2d(-3, 0, Rotation2d.fromDegrees(-90)),
          new Pose2d(-2, -1, Rotation2d.ZERO),
          new Pose2d(-1, 0, Rotation2d.fromDegrees(90)),
          new Pose2d(0, 1, Rotation2d.ZERO),
          new Pose2d(.92, 0, Rotation2d.fromDegrees(-90)),
          new Pose2d(0, -1, Rotation2d.PI),
          new Pose2d(-1, 0, Rotation2d.fromDegrees(90)),
          new Pose2d(-2, 1, Rotation2d.PI),
          new Pose2d(-3, 0, Rotation2d.fromDegrees(-90)),
          new Pose2d(-4, -1, Rotation2d.PI),
          new Pose2d(-4.92, 0, Rotation2d.fromDegrees(90)),
          new Pose2d(-4, 1, Rotation2d.ZERO)
        };
    // 每段外侧各一个普通点，提前开始转向下一次穿越的车头朝向。
    var guides =
        new Translation2d[] {
          new Translation2d(.72, -.72), new Translation2d(-.72, -.72),
          new Translation2d(-1.28, .72), new Translation2d(-2.72, .72),
          new Translation2d(-2.72, -.72), new Translation2d(-1.28, -.72),
          new Translation2d(-.72, .72), new Translation2d(.72, .72),
          new Translation2d(.72, -.72), new Translation2d(-.72, -.72),
          new Translation2d(-1.28, .72), new Translation2d(-2.72, .72),
          new Translation2d(-3.28, -.72), new Translation2d(-4.72, -.72),
          new Translation2d(-4.72, .72)
        };
    var path = PathPlannerPath.startAt(visit(1, post, visits[0], limits));
    for (int i = 0; i < guides.length; i++) {
      var target = new Pose2d(post.plus(visits[i].getTranslation()), visits[i].getRotation());
      // 本练习每次都要求车头朝穿越方向。其他任务可给不同的场地切向。
      var direction = target.getRotation();
      String condition = "crossed-" + (i + 1);
      bindings.registerCondition(condition, () -> crossed(state, target, direction));
      var point = Waypoint.pose(post.plus(guides[i]), visits[i + 1].getRotation(), limits);
      var guide = new PathNode("guide-" + (i + 1), point, EndTolerance.DEFAULT);
      path.withWaypoint(guide)
          .withCondition(condition)
          .withWaypoint(visit(i + 2, post, visits[i + 1], limits))
          .withHandoffDistance(.20);
    }
    return path.build();
  }

  private static PathNode visit(
      int number, Translation2d post, Pose2d offset, PathConstraints limits) {
    var point = Waypoint.pose(post.plus(offset.getTranslation()), offset.getRotation(), limits);
    // 必经点要同时满足车头和前向速度。普通引导点仍用底盘上限。
    return new PathNode("visit-" + number, point, VISIT).withMaxVelocity(1.30);
  }

  static boolean crossed(PoseState state, Pose2d target, Rotation2d direction) {
    var pose = state.getPose();
    var error = pose.relativeTo(target);
    var speed = state.getVelocity().toFieldRelative(pose.getRotation());
    double forward = speed.vx * direction.getCos() + speed.vy * direction.getSin();
    boolean atMark = error.getTranslation().getNorm() <= VISIT.distanceMeters();
    boolean facing = Math.abs(error.getRotation().getRadians()) <= VISIT.angleRadians();
    return atMark && facing && forward > .10;
  }

  private boolean canRunPractice() {
    return container.alliance().orElse(null) == Alliance.BLUE && !RobotState.isFMSAttached();
  }

  @Override
  public void disabledPeriodic() {
    command.recordPreview();
  }

  @Override
  public void start() {
    super.start();
    Scheduler.getDefault().schedule(command);
  }

  @Override
  public void close() {
    command.clearPreview();
  }
}
