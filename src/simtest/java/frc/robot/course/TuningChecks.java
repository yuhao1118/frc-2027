// 从本次整车日志核对同一试次的申请、接纳、构造值和退出，逐拍检查快照不变。
// 跟随、门、停车和取消沿用原有判据。真值只在这里核对起点，不参与驾驶站操作。
package frc.robot.course;

import static frc.robot.pathplanning.TrajectoryConstants.*;
import static frc.robot.support.SimLog.find;
import static org.junit.jupiter.api.Assertions.*;

import com.google.gson.JsonParser;
import combata.world.WorldOptions;
import combata.world.WorldOptions.Exercise;
import frc.robot.auto.AutoChecks;
import frc.robot.course.TuningScenarios.Receipt;
import frc.robot.support.SimLog;
import frc.robot.support.SimLog.Frame;
import java.util.List;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import practice.PracticeStart;

public final class TuningChecks {
  private TuningChecks() {}

  public static void finish(SimLog run, int round, int rounds) {
    var course = WorldOptions.read(Exercise.COURSE_AUTO).course();
    var offer = checkApplied(run, course, round);
    if (round % 2 == 1) assertEquals(0, offer.step(), "对照轮应恢复原值");
    else if (rounds == 5) assertEquals(1, Math.abs(offer.step()), "搜索只允许正负一档");
    else assertNotEquals(0, offer.step(), "中间轮应显式申请试值");
    var done = CourseChecks.finish(run, course, "tune-" + course.id());
    checkEnded(done, offer, "SUCCESS");
    assertEquals(
        done.output("CourseTuning/Receipt"), run.active().getLast().output("CourseTuning/Receipt"));
  }

  public static void cancel(SimLog run) {
    var course = WorldOptions.read(Exercise.COURSE_AUTO).course();
    var offer = checkApplied(run, course, 1);
    AutoChecks.cancel(run, "tune-" + course.id(), CourseScenarios.option(course));
    assertEquals(
        1, run.after().stream().filter(f -> f.event("FollowTrajectory", "INTERRUPT")).count());
    checkEnded(run.after().getFirst(), offer, "CANCELLED");
  }

  public static void teleop(SimLog run) {
    run.checkMode("TELEOPERATED", "Teleop");
    for (var frame : run.active()) {
      assertFalse(frame.event("FollowTrajectory", "INITIALIZE"));
      assertFalse(frame.flag("RealOutputs/CourseTuning/Applied"));
      assertEquals("NOT_SELECTED", receipt(frame).reason());
    }
    AutoChecks.checkStopped(run.active());
  }

  private static Receipt checkApplied(SimLog run, PracticeStart course, int round) {
    var before = run.before().getLast();
    var offer = receipt(before);
    assertTrue(offer.matches(course), offer::toString);
    assertEquals("ACCEPTED", offer.state());
    assertFalse(before.flag("RealOutputs/CourseTuning/Applied"));
    assertTrue(before.flag("RealOutputs/RobotState/Pose/Healthy"));
    assertEquals("NORMAL", before.output("RobotState/Power/Profile"));
    assertEquals(CourseScenarios.option(course), before.output("Auto/Name"));
    var home = course.start();
    var expected = new Pose2d(home.x(), home.y(), Rotation2d.ZERO);
    var actual = before.pose("Simulation/GroundTruth");
    assertTrue(
        actual.getTranslation().getDistance(expected.getTranslation()) <= SETTLE_POSITION_METERS,
        actual::toString);
    assertTrue(
        Math.abs(actual.getRotation().getRadians()) <= SETTLE_ANGLE_RADIANS, actual::toString);
    AutoChecks.checkStopped(run.before());
    int first =
        find(
            run.before(),
            0,
            "接纳本轮",
            f -> {
              var now = receipt(f);
              return now != null && now.state().equals("ACCEPTED") && offer.sameTrial(now);
            });
    assertTrue(receipt(run.before().get(first)).seq() < offer.seq(), "启动前未见两次递增接纳");
    var wire =
        "v1|%s|%d|%s|%s|%s|%d|%d|%d"
            .formatted(
                offer.boot(),
                offer.window(),
                offer.trial(),
                offer.route(),
                offer.axis(),
                offer.step(),
                offer.seq(),
                offer.firstSeq());
    find(run.before(), first, "本轮确认包", f -> f.data().get("CourseTuning/Request", "").equals(wire));
    assertEquals(offer.boot(), before.data().get("CourseTuning/Boot", ""));

    var start = run.active().getFirst();
    assertTrue(start.event("FollowTrajectory", "INITIALIZE"));
    assertEquals("RUNNING", start.output("Auto/Result"));
    assertEquals(expected, start.pose("Drive/PoseReset"));
    checkLimits(start);
    var applied = receipt(start);
    assertEquals("APPLIED", applied.state());
    assertTrue(offer.sameTrial(applied), applied::toString);
    assertEquals(round, applied.run());
    assertEquals(offer.step(), applied.step());
    assertTrue(applied.matches(course), applied::toString);
    // 同一次运行只发布一次采用回执，默认值和约束也要保持不变。
    String frozen = start.output("CourseTuning/Receipt");
    for (var frame : run.active()) {
      if (!frame.output("Auto/Result").equals("RUNNING")) continue;
      assertEquals(offer.boot(), frame.data().get("CourseTuning/Boot", ""));
      assertEquals(frozen, frame.output("CourseTuning/Receipt"), frame::summary);
      assertEquals(round, frame.integer("RealOutputs/CourseTuning/Run"));
      assertTrue(frame.flag("RealOutputs/CourseTuning/Applied"));
      assertEquals(offer.kpXy(), frame.number("RealOutputs/CourseTuning/KpXy"));
      assertEquals(offer.kpHeading(), frame.number("RealOutputs/CourseTuning/KpHeading"));
    }
    System.out.printf(
        "run=%d window=%d trial=%s step=%d kpXy=%f kpHeading=%f%n",
        round, offer.window(), offer.trial(), offer.step(), offer.kpXy(), offer.kpHeading());
    return offer;
  }

  private static void checkLimits(Frame frame) {
    var snapshot = JsonParser.parseString(frame.output("CourseTuning/Receipt")).getAsJsonObject();
    var defaults = followerTuning();
    assertEquals(defaults.kpXy(), snapshot.get("defaultKpXy").getAsDouble());
    assertEquals(defaults.kpHeading(), snapshot.get("defaultKpHeading").getAsDouble());
    assertEquals(
        defaults.maxSpeedMetersPerSecond(), snapshot.get("maxSpeedMetersPerSecond").getAsDouble());
    assertEquals(
        defaults.maxAccelMetersPerSecondSquared(),
        snapshot.get("maxAccelMetersPerSecondSquared").getAsDouble());
    assertEquals(
        defaults.angularAccelRadiansPerSecondSquared(),
        snapshot.get("angularAccelRadiansPerSecondSquared").getAsDouble());
    assertEquals(
        defaults.advanceWindowSeconds(), snapshot.get("advanceWindowSeconds").getAsDouble());
    assertEquals(
        defaults.correctionTimeoutSeconds(),
        snapshot.get("correctionTimeoutSeconds").getAsDouble());
    assertEquals(defaults.sweepMaxStepMeters(), snapshot.get("sweepMaxStepMeters").getAsDouble());
  }

  private static void checkEnded(Frame frame, Receipt offer, String result) {
    var ended = receipt(frame);
    assertEquals("ENDED", ended.state(), ended::toString);
    assertTrue(offer.sameTrial(ended));
    assertEquals(result, ended.result());
    assertEquals("Idle", frame.output("Drive/Request"));
  }

  public static void reject(SimLog run) {
    var course = WorldOptions.read(Exercise.COURSE_AUTO).course();
    assertTrue(
        run.before().stream().allMatch(f -> f.data().get("CourseTuning/Request", "").isEmpty()));
    checkRejected(run, course);
    find(
        run.after(),
        0,
        "恢复普通练习",
        f ->
            f.data().get("DriverStation/OpMode", "").equals(CourseScenarios.option(course))
                && receipt(f).reason().equals("NOT_SELECTED"));
  }

  public static void expire(SimLog run) {
    var course = WorldOptions.read(Exercise.COURSE_AUTO).course();
    var before = run.before();
    int first = accepted(before, 0);
    int ordinary =
        find(
            before,
            first,
            "切换普通项目",
            f ->
                f.data().get("DriverStation/OpMode", "").equals(CourseScenarios.option(course))
                    && receipt(f).reason().equals("NOT_SELECTED"));
    int second = accepted(before, ordinary);
    int disconnected = find(before, second, "驾驶站断开", f -> !f.flag("DriverStation/DSAttached"));
    int third = accepted(before, disconnected);
    var a = receipt(before.get(first));
    var b = receipt(before.get(second));
    var c = receipt(before.get(third));
    assertEquals(a.boot(), b.boot());
    assertEquals(a.boot(), c.boot());
    assertTrue(a.window() < b.window() && b.window() < c.window());
    assertNotEquals(a.trial(), b.trial());
    assertNotEquals(b.trial(), c.trial());
    int expiry =
        find(
            before,
            third,
            "本轮停发过期",
            f -> c.sameTrial(receipt(f)) && receipt(f).reason().equals("EXPIRED"));
    assertTrue(receipt(before.getLast()).window() > c.window());
    for (var frame : before.subList(expiry, before.size())) {
      assertNotEquals("ACCEPTED", receipt(frame).state(), "过期后旧申请复活");
    }
    checkRejected(run, course);
  }

  private static int accepted(List<Frame> frames, int from) {
    return find(
        frames,
        from,
        "接纳",
        f -> {
          var now = receipt(f);
          return now != null && now.state().equals("ACCEPTED");
        });
  }

  private static void checkRejected(SimLog run, PracticeStart course) {
    run.checkMode("UTILITY", "tune-" + course.id());
    var before = run.before().getLast();
    assertEquals("OPEN", receipt(before).state());
    assertEquals(CourseScenarios.option(course), before.output("Auto/Name"));
    CourseChecks.rejected(run, "TUNING_REJECTED");
    for (var frame : run.active()) {
      assertFalse(frame.flag("RealOutputs/CourseTuning/Applied"));
      assertNull(frame.data().get("RealOutputs/Drive/PoseReset"));
      assertEquals("FAULT", frame.output("Auto/Result"));
      assertEquals("REJECTED", receipt(frame).state());
      assertEquals("NOT_READY", receipt(frame).reason());
    }
  }

  private static Receipt receipt(Frame frame) {
    return Receipt.read(frame.output("CourseTuning/Receipt"));
  }
}
