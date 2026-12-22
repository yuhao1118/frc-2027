// 主线程按驾驶站边沿开始计时。物理子步以 WPILib 原生位姿、速度和时间数组保留。
// 在线只报几何结果。自动成功、交还停车以及复算的最终成绩由本次源日志确认。
package frc.robot.sim;

import frc.robot.sim.ArenaModel.Sample;
import java.util.ArrayList;
import java.util.List;
import java.util.function.Consumer;
import org.frcsim.ChassisSpec;
import org.frcsim.course.Course;
import org.frcsim.course.Frame;
import org.frcsim.course.Lap;
import org.littletonrobotics.junction.Logger;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;

final class CourseRecorder implements Consumer<List<Sample>> {
  private static final String KEY = "Simulation/Course/";
  private final Course locked;
  private Course course;
  private final ChassisSpec car;
  private final List<Pose2d> trail = new ArrayList<>();
  private boolean enabled;
  private boolean invalid;
  private boolean auto;
  private Frame latest;
  private Lap lap;
  private int previousSplits;
  private int previousTouches;
  private boolean leftFinish;

  CourseRecorder(Course course, ChassisSpec car) {
    locked = course;
    this.car = car;
    clear();
  }

  @Override
  public void accept(List<Sample> samples) {
    boolean next = RobotState.isEnabled();
    boolean autonomous = RobotState.isAutonomousEnabled();
    boolean start = next && (!enabled || auto != autonomous);
    if (enabled && (!next || start) && lap != null) lap.end();
    if (start) {
      lap = null;
      course = locked;
      if (course == null && autonomous)
        for (var option : Course.values())
          if (RobotState.isOpMode("course-" + option.id())) course = option;
      clear();
    }
    // 跨区驾驶不自动计时。把车停正到起点才开始手动项目。
    if (next && !autonomous && locked == null && !samples.isEmpty()) {
      var at = samples.getLast().car();
      var v = at.fieldVelocity();
      // 已结束的成绩留在画面上。驶离后可停回十字重新跑，不能原地抹掉成绩。
      if (lap != null
          && (lap.failure() != null || lap.completed())
          && course.start().distance(at.pose().x(), at.pose().y()) > .20) leftFinish = true;
      if ((course == null || leftFinish)
          && Math.hypot(v.vx(), v.vy()) < .1
          && Math.abs(v.omega()) < .15
          && Math.abs(Frame.angle(at.pose().yaw())) <= Math.toRadians(2)) {
        for (var option : Course.values()) {
          if (option.start().distance(at.pose().x(), at.pose().y()) <= .05) {
            course = option;
            start = true;
          }
        }
      }
    }
    if (course == null && locked == null) {
      enabled = next;
      auto = autonomous;
      return;
    }
    var times = new double[samples.size()];
    var poses = new Pose2d[samples.size()];
    var velocities = new ChassisVelocities[samples.size()];
    int[] masks = new int[samples.size()];
    boolean changed = false;
    for (int i = 0; i < samples.size(); i++) {
      var sample = samples.get(i);
      if (!sample.firstFault().isEmpty()) invalid = true;
      var p = sample.car().pose();
      var v = sample.car().fieldVelocity();
      latest = new Frame(sample.time(), p.x(), p.y(), p.yaw(), v.vx(), v.vy(), v.omega());
      times[i] = sample.time();
      poses[i] = pose(latest);
      velocities[i] = new ChassisVelocities(v.vx(), v.vy(), v.omega());
      if (next && !start && lap != null) {
        lap.observe(latest);
        masks[i] = lap.footprint().observedCones();
        if (trail.size() < 1500
            && trail.getLast().getTranslation().getDistance(poses[i].getTranslation()) > .06) {
          trail.add(poses[i]);
          changed = true;
        }
      }
    }
    // 本次读输入之前积累的物理步属于上个区间。把边沿帧最后一份真值作为零点。
    if (start && latest != null) {
      lap = new Lap(course, car.length(), car.width(), latest, autonomous);
      leftFinish = false;
      previousSplits = 0;
      previousTouches = 0;
      trail.clear();
      trail.add(pose(latest));
      changed = true;
      Logger.recordOutput(KEY + "Route", course.id());
      Logger.recordOutput(KEY + "StartTime", latest.time());
      Logger.recordOutput(KEY + "Automatic", autonomous);
      Logger.recordOutput(KEY + "LastTouch", new Pose2d[0]);
    }
    enabled = next;
    auto = autonomous;
    Logger.recordOutput(KEY + "Times", times);
    Logger.recordOutput(KEY + "Poses", poses);
    Logger.recordOutput(KEY + "FieldSpeeds", velocities);
    Logger.recordOutput(KEY + "TouchMask", masks);
    if (changed) Logger.recordOutput(KEY + "Trail", trail.toArray(Pose2d[]::new));
    if (lap != null) publish(start);
  }

  boolean inProgress() {
    return enabled && lap != null && lap.failure() == null && !lap.completed();
  }

  private void clear() {
    Logger.recordOutput(KEY + "Route", "");
    Logger.recordOutput(KEY + "Trail", new Pose2d[0]);
    Logger.recordOutput(KEY + "FailureAt", new Pose2d[0]);
    Logger.recordOutput(KEY + "LastTouch", new Pose2d[0]);
    Logger.recordOutput(KEY + "NextGate", new Translation2d[0]);
    Logger.recordOutput(KEY + "Direction", new Translation2d[0]);
    Logger.recordOutput(KEY + "StartTime", -1.);
    Logger.recordOutput(KEY + "Automatic", false);
    Logger.recordOutput(KEY + "Elapsed", -1.);
    Logger.recordOutput(KEY + "LineSeconds", -1.);
    Logger.recordOutput(KEY + "ParkedSeconds", -1.);
    Logger.recordOutput(KEY + "FirstHome", -1.);
    Logger.recordOutput(KEY + "RightEight", -1.);
    Logger.recordOutput(KEY + "Clearance", -1.);
    Logger.recordOutput(KEY + "BoundaryGap", -1.);
    Logger.recordOutput(KEY + "Touches", 0);
    Logger.recordOutput(KEY + "FailureSeconds", -1.);
    Logger.recordOutput(KEY + "GateTimes", new double[0]);
    Logger.recordOutput(KEY + "HeadingErrors", new double[0]);
    Logger.recordOutput(KEY + "Turns", new int[0]);
    Logger.recordOutput(KEY + "Poses", new Pose2d[0]);
    Logger.recordOutput(KEY + "FieldSpeeds", new ChassisVelocities[0]);
    Logger.recordOutput(KEY + "Times", new double[0]);
    Logger.recordOutput(KEY + "TouchMask", new int[0]);
    Logger.recordOutput(KEY + "GeometryScore", -1.);
    Logger.recordOutput(KEY + "PenaltySeconds", 0.);
    Logger.recordOutput(KEY + "Passed", 0);
    Logger.recordOutput(KEY + "Failure", "");
    Logger.recordOutput(KEY + "Next", "");
  }

  private void publish(boolean start) {
    var foot = lap.footprint();
    Logger.recordOutput(KEY + "Passed", lap.passed());
    Logger.recordOutput(KEY + "Elapsed", lap.elapsed());
    Logger.recordOutput(KEY + "LineSeconds", lap.finishSeconds());
    Logger.recordOutput(KEY + "ParkedSeconds", lap.stoppedSeconds());
    Logger.recordOutput(KEY + "PenaltySeconds", lap.penalty());
    double score = lap.score();
    if (invalid) score = -1;
    Logger.recordOutput(KEY + "GeometryScore", score);
    Logger.recordOutput(KEY + "Clearance", foot.clearance());
    Logger.recordOutput(KEY + "BoundaryGap", foot.boundary());
    Logger.recordOutput(KEY + "Touches", foot.touches());
    if (foot.touches() != previousTouches) {
      previousTouches = foot.touches();
      Logger.recordOutput(KEY + "LastTouch", new Pose2d[] {pose(foot.lastTouch())});
    }
    String issue = "";
    Pose2d[] error = {};
    double when = -1;
    if (lap.failure() != null) {
      issue = lap.failure().reason();
      error = new Pose2d[] {pose(lap.failure().at())};
      when = lap.elapsed(lap.failure().at());
    }
    if (invalid) issue = "PHYSICS";
    Logger.recordOutput(KEY + "Failure", issue);
    Logger.recordOutput(KEY + "FailureAt", error);
    Logger.recordOutput(KEY + "FailureSeconds", when);
    Logger.recordOutput(KEY + "Turns", lap.turns());
    double first = -1;
    double right = -1;
    if (course == Course.DOUBLE_EIGHT && lap.passed() >= 8) {
      first = lap.elapsed(lap.splits().get(7).at());
      if (lap.stoppedSeconds() >= 0) right = lap.stoppedSeconds() - first;
    }
    Logger.recordOutput(KEY + "FirstHome", first);
    Logger.recordOutput(KEY + "RightEight", right);
    if (start || lap.passed() != previousSplits) {
      previousSplits = lap.passed();
      Logger.recordOutput(
          KEY + "GateTimes", lap.splits().stream().mapToDouble(s -> lap.elapsed(s.at())).toArray());
      Logger.recordOutput(
          KEY + "HeadingErrors",
          lap.splits().stream().mapToDouble(Lap.Split::headingError).toArray());
      String next = "FINISH";
      Translation2d[] segment = {};
      var gate = lap.next();
      if (gate != null) {
        next = gate.point() + "_" + gate.direction();
        double x = gate.point().x;
        double y = gate.point().y;
        if (gate.direction() == Course.Direction.TURN) segment = ArenaLayout.circle(x, y, .1);
        else if (gate.verticalLine())
          segment =
              new Translation2d[] {new Translation2d(x, y - .3), new Translation2d(x, y + .3)};
        else
          segment =
              new Translation2d[] {new Translation2d(x - .3, y), new Translation2d(x + .3, y)};
      }
      Logger.recordOutput(KEY + "Direction", arrow(gate));
      Logger.recordOutput(KEY + "Next", next);
      Logger.recordOutput(KEY + "NextGate", segment);
    }
  }

  private static Translation2d[] arrow(Course.Gate gate) {
    if (gate == null || gate.direction() == Course.Direction.TURN) return new Translation2d[0];
    var center = new Translation2d(gate.point().x, gate.point().y);
    double angle =
        switch (gate.direction()) {
          case EAST -> 0;
          case WEST -> Math.PI;
          case NORTH -> Math.PI / 2;
          case SOUTH -> -Math.PI / 2;
          case TURN -> throw new IllegalStateException();
        };
    var rotation = new Rotation2d(angle);
    var tip = center.plus(new Translation2d(.34, 0).rotateBy(rotation));
    return new Translation2d[] {
      center,
      tip,
      center.plus(new Translation2d(.20, .13).rotateBy(rotation)),
      tip,
      center.plus(new Translation2d(.20, -.13).rotateBy(rotation))
    };
  }

  private static Pose2d pose(Frame p) {
    return new Pose2d(p.x(), p.y(), new Rotation2d(p.yaw()));
  }
}
