// 从本次驾驶站、预览与调度记录核对选路、终态和退出。控制与物理判定分开。
// 红方和未知联盟必须拒绝，恢复到正确联盟后才允许起步。
package frc.robot.course;

import static frc.robot.support.SimLog.find;
import static org.junit.jupiter.api.Assertions.*;

import frc.robot.auto.AutoChecks;
import frc.robot.support.SimLog;
import frc.sim.combata.WorldOptions;
import frc.sim.combata.WorldOptions.Exercise;
import org.frcsim.course.Course;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

public final class CourseChecks {
  private CourseChecks() {}

  public static void redSide(SimLog run) {
    var option = CourseScenarios.option(WorldOptions.read(Exercise.COURSE_SELECT).course());
    run.checkMode("AUTONOMOUS", option, 1);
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
        "AUTONOMOUS",
        CourseScenarios.option(WorldOptions.read(Exercise.COURSE_SELECT).course()),
        0);
    rejected(run, "UNKNOWN_ALLIANCE");
  }

  private static void rejected(SimLog run, String reason) {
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
    AutoChecks.cancel(run, CourseScenarios.option(Course.DOUBLE_EIGHT));
    assertEquals(2, run.active().getLast().integer("RealOutputs/Auto/GateIndex"));
  }

  public static void blocked(SimLog run) {
    var last = run.active().getLast();
    assertTrue(last.integer("RealOutputs/Simulation/Arena/ContactCount") > 0);
    assertTrue(last.pose("Simulation/GroundTruth").getX() < 4.58);
    assertTrue(
        last.output("Auto/Result").equals("TIMEOUT") || last.output("Auto/Result").equals("FAULT"),
        last.summary("Auto/Result", "Auto/Reason"));
    assertEquals("Idle", last.output("Drive/Request"));
  }

  public static void finish(SimLog run) {
    var options = WorldOptions.read(Exercise.COURSE_AUTO);
    run.checkMode("AUTONOMOUS", CourseScenarios.option(options.course()));
    String pace = System.getProperty("frc.sim.pace", "standard");
    String file = "practice-v3-6766-a-" + pace + "-" + options.course().id();
    var active = run.active();
    var last = active.getLast();
    assertEquals(file, last.output("Auto/TrajectoryName"));
    assertEquals(0, last.integer("RealOutputs/Simulation/Arena/ContactCount"));
    assertEquals("SUCCESS", last.output("Auto/Result"), last.summary("Auto/Reason"));
    int end = find(active, 0, "完成跟随", f -> f.event("FollowTrajectory", "FINISH"));
    assertTrue(last.time() - active.get(end).time() >= .50, "停车观察不足");
    var home = options.course().start();
    AutoChecks.checkSettled(active, end, new Pose2d(home.x(), home.y(), Rotation2d.ZERO));
    assertEquals(
        last.integer("RealOutputs/Auto/Gates"), last.integer("RealOutputs/Auto/GateIndex"));
    for (var frame : active.subList(end + 1, active.size())) {
      assertEquals("Idle", frame.output("Drive/Request"));
      assertTrue(frame.modelSpeed() < .10);
    }
  }
}
