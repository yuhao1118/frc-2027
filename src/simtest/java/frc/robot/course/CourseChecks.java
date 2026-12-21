// 从本次驾驶站、预览与调度记录核对选路、终态和退出。控制与物理判定分开。
// 错选和未知联盟必须拒绝，恢复到正确联盟后才允许起步。
package frc.robot.course;

import static frc.robot.support.SimLog.find;
import static org.junit.jupiter.api.Assertions.*;

import frc.robot.auto.AutoChecks;
import frc.robot.sim.WorldOptions;
import frc.robot.sim.WorldOptions.Exercise;
import frc.robot.support.SimLog;
import org.wpilib.math.geometry.Pose2d;

public final class CourseChecks {
  private CourseChecks() {}

  public static void wrongCourse(SimLog run) {
    String other = CourseScenarios.other(WorldOptions.read(Exercise.COURSE_SELECT).course());
    run.checkMode("AUTONOMOUS", other);
    assertEquals(other, run.active().getFirst().output("Auto/PreviewRejected"));
    rejected(run, "UNKNOWN_ROUTE");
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
    verify(run, Exercise.COURSE_CANCEL);
    AutoChecks.cancel(run, "course-double-eight");
    assertEquals(2, run.active().getLast().integer("RealOutputs/Auto/GateIndex"));
  }

  public static void blocked(SimLog run) {
    verify(run, Exercise.COURSE_BLOCKED);
    var last = run.active().getLast();
    assertTrue(last.integer("RealOutputs/Simulation/Arena/ContactCount") > 0);
    assertTrue(last.pose("Simulation/GroundTruth").getX() < 3.58);
    assertTrue(
        last.output("Auto/Result").equals("TIMEOUT") || last.output("Auto/Result").equals("FAULT"),
        last.summary("Auto/Result", "Auto/Reason"));
    assertEquals("Idle", last.output("Drive/Request"));
  }

  public static void finish(SimLog run) {
    verify(run, Exercise.COURSE_AUTO);
    var active = run.active();
    var last = active.getLast();
    assertEquals("SUCCESS", last.output("Auto/Result"), last.summary("Auto/Reason"));
    int end = find(active, 0, "完成跟随", f -> f.event("FollowTrajectory", "FINISH"));
    assertTrue(last.time() - active.get(end).time() >= .50, "停车观察不足");
    assertEquals(
        last.integer("RealOutputs/Auto/Gates"), last.integer("RealOutputs/Auto/GateIndex"));
    for (var frame : active.subList(end + 1, active.size())) {
      assertEquals("Idle", frame.output("Drive/Request"));
      assertTrue(frame.modelSpeed() < .10);
    }
  }

  private static void verify(SimLog run, Exercise exercise) {
    var options = WorldOptions.read(exercise);
    var first = run.active().getFirst();
    var last = run.active().getLast();
    run.checkMode("AUTONOMOUS", CourseScenarios.option(options.course()));
    assertEquals(options.course().id(), first.data().get("Course/RouteSet", ""));
    assertEquals(options.pace(), first.data().get("Course/Pace", ""));
    assertEquals(
        "course-v1-6766-a-" + options.pace() + "-" + options.course().id(),
        first.output("Auto/TrajectoryName"));
    assertTrue(
        first.data().get("RealOutputs/Auto/Trajectory", Pose2d.struct, new Pose2d[0]).length > 2);
    find(
        run.active(),
        0,
        "正常调度",
        f -> f.event("FollowTrajectory", "INITIALIZE") && f.number("RealOutputs/Auto/Phase") == 0);
    System.out.printf(
        "%s 末门 %d，阶段 %.3f s，终点 %s，%s%n",
        first.output("Auto/TrajectoryName"),
        last.integer("RealOutputs/Auto/GateIndex"),
        last.number("RealOutputs/Auto/Phase"),
        last.pose("Simulation/GroundTruth"),
        last.summary("Auto/Result", "Auto/Reason"));
  }
}
