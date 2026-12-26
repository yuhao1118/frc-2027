// 从本次驾驶站、预览与调度记录核对选路、终态和退出。控制与物理判定分开。
// 红方和未知联盟必须拒绝，恢复到正确联盟后才允许起步。
package frc.robot.course;

import static frc.robot.support.SimLog.find;
import static org.junit.jupiter.api.Assertions.*;

import combata.world.WorldOptions;
import combata.world.WorldOptions.Exercise;
import frc.robot.auto.AutoChecks;
import frc.robot.drive.ArenaChecks;
import frc.robot.pathplanning.TrajectoryConstants;
import frc.robot.pathplanning.pathloader.ChoreoPathLoader;
import frc.robot.support.SimLog;
import frc.robot.support.SimLog.Frame;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import practice.PracticeStart;

public final class CourseChecks {
  private CourseChecks() {}

  public static void unreviewed(SimLog run) {
    run.checkMode("UTILITY", "course-slalom");
    var preview = run.before().getLast();
    assertEquals("course-slalom", preview.output("Auto/PreviewRejected"));
    assertEquals("UNREVIEWED_LAYOUT", preview.output("Auto/PreviewReason"));
    assertEquals("", preview.output("Auto/TrajectoryName"));
    rejected(run, "UNKNOWN_ROUTE");
  }

  public static void redSide(SimLog run) {
    var option = CourseScenarios.option(WorldOptions.read(Exercise.COURSE_SELECT).course());
    run.checkMode("UTILITY", option, 1);
    var first = run.active().getFirst();
    var initial = WorldOptions.read(Exercise.COURSE_SELECT).initialPose();
    assertEquals(
        0,
        initial.getTranslation().getDistance(first.pose("Simulation/GroundTruth").getTranslation()),
        .003,
        "切换预览不应搬车");
    assertEquals(option, first.output("Auto/PreviewRejected"));
    assertEquals(
        0, first.data().get("RealOutputs/Auto/Trajectory", Pose2d.struct, new Pose2d[0]).length);
    assertTrue(run.active().getLast().flag("RealOutputs/Auto/RedRejected"));
    rejected(run, "UNKNOWN_ALLIANCE");
  }

  public static void unknownSide(SimLog run) {
    run.checkMode(
        "UTILITY", CourseScenarios.option(WorldOptions.read(Exercise.COURSE_SELECT).course()), 0);
    rejected(run, "UNKNOWN_ALLIANCE");
  }

  static void rejected(SimLog run, String reason) {
    assertEquals(reason, run.active().getLast().output("Auto/Reason"));
    for (var f : run.active()) {
      assertEquals("Idle", f.output("Drive/Request"), f.summary());
      assertTrue(f.modelSpeed() < .02);
    }
  }

  public static void recovered(SimLog run) {
    AutoChecks.cancel(
        run, CourseScenarios.option(WorldOptions.read(Exercise.COURSE_SELECT).course()));
  }

  public static void cancel(SimLog run) {
    AutoChecks.cancel(run, CourseScenarios.option(PracticeStart.DOUBLE_EIGHT));
    assertEquals(2, run.active().getLast().integer("RealOutputs/Auto/GateIndex"));
  }

  public static void restarted(SimLog run) {
    reference(run, "slalom");
    AutoChecks.finish(run, "course-slalom", new Pose2d(1, 5, Rotation2d.ZERO));
    var last = run.active().getLast();
    assertEquals(
        last.integer("RealOutputs/Auto/Gates"), last.integer("RealOutputs/Auto/GateIndex"));
    assertEquals(0, last.integer("RealOutputs/Simulation/Arena/ContactCount"));
  }

  public static void blocked(SimLog run) {
    run.checkMode("UTILITY", "course-sprint");
    var frames = run.active();
    int begin = find(frames, 0, "启动跟随", f -> f.event("FollowTrajectory", "INITIALIZE"));
    int hit = ArenaChecks.hit(frames, "Block");
    assertTrue(hit > begin, "启动前已接触挡墙");
    assertTrue(frames.stream().allMatch(f -> ArenaChecks.truth(f).getX() < 4.58), "距墙不足 42 cm");
    var last = frames.getLast();
    assertTrue(last.integer("RealOutputs/Simulation/Arena/ContactCount") > 0);
    assertTrue(
        last.output("Auto/Result").equals("TIMEOUT") || last.output("Auto/Result").equals("FAULT"),
        last.summary("Auto/Result", "Auto/Reason"));
    assertEquals("Idle", last.output("Drive/Request"));
  }

  // 预览和实际跟随都要用本车的同一份 Choreo 文件。交叉点按时相取样，不能拿最近的路段代替。
  public static void reference(SimLog run, String id) {
    String file = "practice-v3-6766-a-standard-" + id;
    var path = new ChoreoPathLoader().load(file).orElseThrow();
    var preview = run.before().getLast();
    assertEquals(file, preview.output("Auto/TrajectoryName"));
    assertArrayEquals(
        path.getPoses(),
        preview.data().get("RealOutputs/Auto/Trajectory", Pose2d.struct, new Pose2d[0]));
    var first = run.active().getFirst();
    assertEquals(file, first.output("Auto/TrajectoryName"));
    double speed = TrajectoryConstants.MAX_VELOCITY_METERS_PER_SECOND;
    double acceleration = TrajectoryConstants.MAX_ACCELERATION_METERS_PER_SECOND_SQUARED;
    assertEquals(speed, first.number("RealOutputs/Auto/SpeedLimit"));
    assertEquals(acceleration, first.number("RealOutputs/Auto/AccelerationLimit"));
    double worstTracking = 0;
    double worstEstimate = 0;
    int samples = 0;
    for (var f : run.active()) {
      if (!f.output("Auto/Result").equals("RUNNING")) continue;
      var sample = path.sampleAt(f.number("RealOutputs/Auto/Phase"), false).orElseThrow();
      assertEquals(
          Math.hypot(sample.vx, sample.vy), f.number("RealOutputs/Auto/ReferenceSpeedMps"), 1e-6);
      var target = sample.getPose();
      assertEquals(target, f.pose("Auto/TargetPose"));
      var truth = f.pose("Simulation/GroundTruth").getTranslation();
      worstTracking = Math.max(worstTracking, truth.getDistance(target.getTranslation()));
      worstEstimate =
          Math.max(
              worstEstimate,
              truth.getDistance(f.pose("RobotState/Pose/FusedPose").getTranslation()));
      samples++;
    }
    assertTrue(samples > 0);
    System.out.printf(
        "%s，%d 帧，速度/加速度上限 %.2f / %.2f，真值距目标最远 %.3f m，定位最大偏差 %.3f m%n",
        file, samples, speed, acceleration, worstTracking, worstEstimate);
  }

  public static void finish(SimLog run) {
    var options = WorldOptions.read(Exercise.COURSE_AUTO);
    finish(run, options.course(), CourseScenarios.option(options.course()));
  }

  static Frame finish(SimLog run, PracticeStart course, String option) {
    run.checkMode("UTILITY", option);
    assertEquals(CourseScenarios.option(course), run.active().getFirst().output("Auto/Name"));
    reference(run, course.id());
    var active = run.active();
    var last = active.getLast();
    assertEquals(0, last.integer("RealOutputs/Simulation/Arena/ContactCount"));
    assertEquals("SUCCESS", last.output("Auto/Result"), last.summary("Auto/Reason"));
    int end = find(active, 0, "完成跟随", f -> f.event("FollowTrajectory", "FINISH"));
    assertTrue(last.time() - active.get(end).time() >= .50, "停车观察不足");
    var home = course.start();
    AutoChecks.checkSettled(active, end, new Pose2d(home.x(), home.y(), Rotation2d.ZERO));
    assertEquals(
        last.integer("RealOutputs/Auto/Gates"), last.integer("RealOutputs/Auto/GateIndex"));
    for (var frame : active.subList(end + 1, active.size())) {
      assertEquals("Idle", frame.output("Drive/Request"));
      assertTrue(frame.modelSpeed() < .10);
      assertEquals(0., frame.number("RealOutputs/Auto/ReferenceSpeedMps"));
    }
    return active.get(end);
  }
}
