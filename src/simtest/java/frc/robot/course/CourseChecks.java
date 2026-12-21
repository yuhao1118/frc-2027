// 从本次驾驶站、预览与调度记录核对选路、终态和退出。控制与物理判定分开。
// 错选和未知联盟必须拒绝，恢复到正确联盟后才允许起步。
package frc.robot.course;

import static frc.robot.support.SimLog.find;
import static org.junit.jupiter.api.Assertions.*;

import frc.robot.auto.AutoChecks;
import frc.robot.sim.WorldOptions;
import frc.robot.sim.WorldOptions.Exercise;
import frc.robot.support.SimLog;
import org.frcsim.course.Course;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

public final class CourseChecks {
  private CourseChecks() {}

  public static void mistakes(SimLog run) {
    run.checkMode("TELEOPERATED", "Teleop");
    var course = WorldOptions.read(Exercise.COURSE_DRIVE).course();
    var trace = CourseTrace.read(run, course, false);
    var lap = trace.lap();
    assertFalse(lap.completed());
    assertNotNull(lap.failure());
    assertEquals(-1, lap.score());
    switch (course) {
      case DOUBLE_EIGHT -> {
        assertEquals("EXPECTED_H_NORTH_GOT_AS_WEST", lap.failure().reason());
        assertEquals(0, lap.passed());
      }
      case SPRINT -> {
        int crossings = 0;
        boolean before = true;
        for (var step : trace.samples()) {
          if (before != (step.x() < Course.Point.FIRST.x)) crossings++;
          before = step.x() < Course.Point.FIRST.x;
        }
        System.out.printf("直道第一线原始穿越 %d 次，计分过门 %d 次%n", crossings, lap.passed());
        assertTrue(crossings >= 4, "未实际产生过线抖动");
        assertEquals(1, lap.passed());
        assertEquals("EXPECTED_MID_EAST_GOT_FIRST_WEST", lap.failure().reason());
        assertTrue(lap.failure().at().vx() < -.2, "真正反向而非抖动");
      }
      case SLALOM -> {
        assertEquals("OUT", lap.failure().reason());
        assertTrue(lap.footprint().boundary() < 0);
        assertEquals(2, lap.footprint().touches());
        int episodes = 0;
        boolean touching = false;
        int continuous = 0;
        for (var f : run.active()) {
          int[] masks = f.data().get("RealOutputs/Simulation/Course/TouchMask", new int[0]);
          for (int mask : masks) {
            assertTrue(mask == 0 || mask == 1, "只接触 A 桩");
            if (mask == 1 && !touching) episodes++;
            if (mask == 0 && touching) {
              System.out.printf("A 桩第 %d 次连续接触 %d 步%n", episodes, continuous);
              assertTrue(continuous >= 40);
              continuous = 0;
            }
            touching = mask == 1;
            if (touching) continuous++;
          }
          assertEquals(5.0 * episodes, f.number("RealOutputs/Simulation/Course/PenaltySeconds"));
        }
        assertFalse(touching);
        assertEquals(2, episodes);
      }
    }
  }

  public static void wrongCourse(SimLog run) {
    String other = CourseScenarios.other(WorldOptions.read(Exercise.COURSE_SELECT).course());
    run.checkMode("AUTONOMOUS", other);
    assertEquals(other, run.active().getFirst().output("Auto/PreviewRejected"));
    rejected(run, "UNKNOWN_ROUTE");
  }

  public static void redSide(SimLog run) {
    var option = CourseScenarios.option(WorldOptions.read(Exercise.COURSE_SELECT).course());
    run.checkMode("AUTONOMOUS", option, 1);
    var first = run.active().getFirst();
    assertEquals(option, first.output("Auto/PreviewRejected"));
    assertEquals(
        0, first.data().get("RealOutputs/Auto/Trajectory", Pose2d.struct, new Pose2d[0]).length);
    assertTrue(run.active().getLast().flag("RealOutputs/Course/RedRejected"));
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
    verify(run, Exercise.COURSE_CANCEL);
    var lap = CourseTrace.read(run, Course.DOUBLE_EIGHT, true).lap();
    assertFalse(lap.completed());
    assertEquals(8, lap.passed());
    assertArrayEquals(new int[] {1, -1, 0}, lap.turns());
    assertEquals("MISSING_H", lap.failure().reason());
    AutoChecks.cancel(run, "course-double-eight");
    assertEquals(2, run.active().getLast().integer("RealOutputs/Auto/GateIndex"));
  }

  public static void blocked(SimLog run) {
    verify(run, Exercise.COURSE_BLOCKED);
    var lap = CourseTrace.read(run, Course.SPRINT, true).lap();
    assertFalse(lap.completed());
    assertEquals(1, lap.passed());
    assertEquals("MISSING_MID", lap.failure().reason());
    var last = run.active().getLast();
    assertTrue(last.integer("RealOutputs/Simulation/Arena/ContactCount") > 0);
    assertTrue(last.pose("Simulation/GroundTruth").getX() < 4.58);
    assertTrue(
        last.output("Auto/Result").equals("TIMEOUT") || last.output("Auto/Result").equals("FAULT"),
        last.summary("Auto/Result", "Auto/Reason"));
    assertEquals("Idle", last.output("Drive/Request"));
  }

  public static void finish(SimLog run) {
    verify(run, Exercise.COURSE_AUTO);
    var options = WorldOptions.read(Exercise.COURSE_AUTO);
    var trace = CourseTrace.read(run, options.course(), true);
    var lap = trace.lap();
    CourseMetrics.report(run, options, trace);
    for (var frame : run.active())
      assertEquals("WAITING", frame.output("Simulation/Drill/Status"), "计时科目误触障碍计时");
    assertTrue(lap.completed(), () -> "赛道未完成 " + lap.failure());
    assertEquals(0, lap.penalty(), "主验收只计零罚时");
    if (options.course() == Course.DOUBLE_EIGHT)
      assertArrayEquals(new int[] {1, -2, 1}, lap.turns());
    var active = run.active();
    var last = active.getLast();
    assertEquals("SUCCESS", last.output("Auto/Result"), last.summary("Auto/Reason"));
    int end = find(active, 0, "完成跟随", f -> f.event("FollowTrajectory", "FINISH"));
    assertTrue(last.time() - active.get(end).time() >= .50, "停车观察不足");
    var home = options.course().start();
    AutoChecks.checkSettled(active, end, new Pose2d(home.x, home.y, Rotation2d.ZERO));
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
        "practice-v3-6766-a-" + options.pace() + "-" + options.course().id(),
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
