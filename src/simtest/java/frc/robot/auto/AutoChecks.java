// 按本次启动的 FollowTrajectory 验证成功或取消。蓝方练习路线的预期终点由测试给出。
// 完成前检查主动停车，释放底盘后核对轮程与模型速度，以及估计与模型位姿。
package frc.robot.auto;

import static frc.robot.pathplanning.TrajectoryConstants.*;
import static frc.robot.support.SimLog.find;
import static org.junit.jupiter.api.Assertions.*;

import frc.robot.subsystems.vision.VisionIOInputsAutoLogged;
import frc.robot.support.SimLog;
import frc.robot.support.SimLog.Frame;
import java.util.List;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;

public final class AutoChecks {
  // 即使选错轨迹，控制仍可能正确追到它自己报告的目标。这里独立约定场地坐标和朝向。
  private static Pose2d expectedBlueEndpoint(String route) {
    return switch (route) {
      case "practice-obstacle" -> new Pose2d(15.2, 4, new Rotation2d());
      case "straight" -> new Pose2d(4, 2, new Rotation2d());
      case "arc" -> new Pose2d(4, 3, new Rotation2d(1));
      default -> throw new IllegalArgumentException("未约定蓝方终点 " + route);
    };
  }

  public static void finish(SimLog run, String route) {
    int moving = checkStart(run, route, route);
    var active = run.active();
    int end = find(active, moving, "路线终态", frame -> !"RUNNING".equals(frame.output("Auto/Result")));
    checkFinish(active, end, route, expectedBlueEndpoint(route));
  }

  private static void checkFinish(List<Frame> active, int end, String route, Pose2d expected) {
    Frame done = active.get(end);
    assertEquals("SUCCESS", done.output("Auto/Result"), summary(done));
    assertTrue(done.event("FollowTrajectory", "FINISH"), "成功时缺少 FollowTrajectory 结束事件");

    System.out.printf(
        "%s 蓝方预期终点 (%.3f m, %.3f m, %.3f rad)%n",
        route, expected.getX(), expected.getY(), expected.getRotation().getRadians());
    checkReportedTarget(route, expected, done.pose("Auto/TargetPose"));
    var parking = active.subList(end, active.size());
    assertAll(
        () -> checkSettled(active, end, expected),
        () -> checkParking(parking),
        () -> checkParkedPose(parking, expected, "RobotState/Pose/FusedPose"),
        () -> checkParkedPose(parking, expected, "Simulation/GroundTruth"));
  }

  public static void example(SimLog run) {
    int lift = checkLiftStart(run);
    var active = run.active();
    int back = find(active, lift, "返程", f -> f.event("FollowTrajectory", "INITIALIZE"));
    var start = active.get(back);
    assertEquals("back", start.output("Auto/Name"));
    assertEquals("SUCCESS", start.output("Superstructure/RequestStatus"));
    assertEquals("NONE", start.output("Superstructure/BlockedBy"));
    assertEquals(1.1, start.number("RealOutputs/Elevator/Position"), .03);
    assertTrue(start.flag("RealOutputs/Elevator/AtGoal"));
    assertEquals(2, start.pose("Drive/PoseReset").getX(), 1e-6, "返程重置了位姿");
    int end = find(active, back, "返程停车", f -> f.event("FollowTrajectory", "FINISH"));
    assertEquals(2, active.stream().filter(f -> f.event("FollowTrajectory", "INITIALIZE")).count());
    assertEquals("SUCCESS", active.getLast().output("Auto/Example"));
    checkFinish(
        active.subList(back, active.size()), end - back, "back", new Pose2d(2, 2, Rotation2d.ZERO));
  }

  public static void cancelExample(SimLog run) {
    checkLiftStart(run);
    assertEquals("WAITING", run.active().getLast().output("Auto/Example"));
    assertTrue(run.after().getFirst().event("ExampleAuto", "INTERRUPT"));
    assertEquals("INCOMPLETE", run.after().getLast().output("Auto/Example"));
    assertTrue(run.after().stream().noneMatch(f -> f.event("FollowTrajectory", "INITIALIZE")));
  }

  private static int checkLiftStart(SimLog run) {
    run.checkMode("AUTONOMOUS", "example");
    var active = run.active();
    int out = find(active, 0, "去程", f -> f.event("FollowTrajectory", "INITIALIZE"));
    assertEquals("straight", active.get(out).output("Auto/Name"));
    int stop = find(active, out, "去程结束", f -> f.event("FollowTrajectory", "FINISH"));
    assertEquals("SUCCESS", active.get(stop).output("Auto/Result"));
    var expected = expectedBlueEndpoint("straight");
    checkSettled(active, stop, expected);
    int lift =
        find(active, stop, "等待上升", f -> "MOVE_UPPER".equals(f.output("Superstructure/State")));
    int resume = lift;
    while (resume < active.size() && !active.get(resume).event("FollowTrajectory", "INITIALIZE"))
      resume++;
    for (Frame frame : active.subList(stop, resume)) {
      assertEquals("Idle", frame.output("Drive/Request"));
      assertTrue(
          PoseError.between(frame.pose("Simulation/GroundTruth"), expected).withinTolerance());
    }
    return lift;
  }

  public static void disable(SimLog run) {
    cancel(run, "straight");
    var first = run.active().getFirst();
    var before = run.before().getLast();
    var at = before.pose("Simulation/GroundTruth");
    var reset = first.pose("Drive/PoseReset");
    checkReportedTarget("straight", reset, first.pose("RobotState/Pose/FusedPose"));
    checkReportedTarget("车身摆位", at, first.pose("Simulation/GroundTruth"));

    // 让 DS 从另一处摆位启动直线，第一帧定位重置时车轮仍静止。直接检查在途曝光，不要求融合器收下。
    if (at.getTranslation().getDistance(reset.getTranslation()) < .10) return;
    assertTrue(
        before
                .pose("RobotState/Pose/FusedPose")
                .getTranslation()
                .getDistance(reset.getTranslation())
            > .05);
    String charge = "RealOutputs/Simulation/Battery/AmpHours";
    assertTrue(before.number(charge) > 0 && first.number(charge) >= before.number(charge));
    for (String name : List.of("SampleDriveRotorRotations", "SampleYawRadians")) {
      String key = "Drive/State/" + name;
      double[] previous = sampleNearStart(run.before().reversed(), key, first.time());
      double[] current = sampleNearStart(run.active(), key, first.time());
      int width = 1;
      if (name.equals("SampleDriveRotorRotations")) width = 4;
      for (int i = 0; i < width; i++)
        assertEquals(previous[previous.length - width + i], current[i], 1e-4, name);
    }
    var raw = new VisionIOInputsAutoLogged();
    for (var frame : run.active()) {
      if (frame.time() > first.time() + .2) break;
      raw.fromLog(frame.data().getSubtable("Vision/Frames"));
      for (var shot : raw.measurements) {
        if (shot.captureTime() >= first.time() || shot.publishTime() <= first.time()) continue;
        System.out.printf(
            "机身 (%.3f, %.3f) m，定位重置到 (%.3f, %.3f) m。曝光 %.4f s < 重置 %.4f s < 送达 %.4f s%n",
            at.getX(),
            at.getY(),
            reset.getX(),
            reset.getY(),
            shot.captureTime(),
            first.time(),
            shot.publishTime());
        return;
      }
    }
    fail("重置前曝光的图像没有在重置后到达");
  }

  private static double[] sampleNearStart(List<Frame> frames, String key, double resetTime) {
    for (var frame : frames) {
      if (Math.abs(frame.time() - resetTime) > .05) break;
      double[] values = frame.numbers(key);
      if (values.length != 0) return values;
    }
    return fail("重置附近缺少样本 " + key);
  }

  public static void cancel(SimLog run, String route) {
    cancel(run, route, route);
  }

  public static void cancel(SimLog run, String option, String route) {
    checkStart(run, option, route);
    assertEquals("RUNNING", run.active().getLast().output("Auto/Result"));
    var disabled = run.after();
    int cancelled =
        find(
            disabled,
            0,
            "取消",
            frame ->
                frame.event("FollowTrajectory", "INTERRUPT")
                    && "CANCELLED".equals(frame.output("Auto/Result")));
    for (Frame frame : disabled.subList(cancelled, disabled.size())) {
      assertEquals("Idle", frame.output("Drive/Request"), summary(frame));
      assertFalse(frame.event("FollowTrajectory", "INITIALIZE"));
    }
    System.out.printf(
        "取消后速度 %.3f → %.3f m/s%n",
        disabled.getFirst().modelSpeed(), disabled.getLast().modelSpeed());
    assertTrue(disabled.getLast().modelSpeed() <= SETTLE_SPEED_METERS_PER_SECOND, "禁用后模型仍在运动");
  }

  private static int checkStart(SimLog run, String option, String route) {
    String mode = "AUTONOMOUS";
    if (route.equals("practice-obstacle")
        || (route.startsWith("course-") && System.getProperty("frc.sim.pace") == null)) {
      mode = "UTILITY";
    }
    run.checkMode(mode, option);
    var active = run.active();
    int init =
        find(
            active,
            0,
            "初始化 FollowTrajectory",
            frame -> frame.event("FollowTrajectory", "INITIALIZE"));
    var first = active.get(init);
    assertEquals(route, first.output("Auto/Name"));
    assertEquals("RUNNING", first.output("Auto/Result"), summary(first));
    assertEquals(0, first.number("RealOutputs/Auto/Phase"), "本次路线未从起点开始");
    return find(
        active,
        init,
        "路线推进和实际运动",
        frame ->
            "Velocity".equals(frame.output("Drive/Request"))
                && frame.number("RealOutputs/Auto/Phase") > 0
                && frame.modelSpeed() > SETTLE_SPEED_METERS_PER_SECOND);
  }

  private static String summary(Frame frame) {
    return frame.summary("Auto/Result", "Auto/Reason", "Drive/Request");
  }

  private static void checkReportedTarget(String route, Pose2d expected, Pose2d reported) {
    // 比较的是两份目标值，只留浮点余量。车辆到点容差在 settled 中单独应用。
    double distance = reported.getTranslation().getDistance(expected.getTranslation());
    double angle = Math.abs(reported.getRotation().minus(expected.getRotation()).getRadians());
    assertTrue(
        distance <= 1e-6 && angle <= 1e-6,
        () ->
            route
                + " 目标终点不符，预期 "
                + expected
                + "，Auto/TargetPose 为 "
                + reported
                + "，相差 "
                + distance
                + " m 和 "
                + angle
                + " rad");
  }

  public static void checkSettled(List<Frame> active, int end, Pose2d expected) {
    Frame done = active.get(end);
    var window = stableWindow(active.subList(0, end + 1));
    for (Frame frame : window) {
      assertTrue(settled(frame, expected), () -> frame.time() + " s 未在预期终点停稳 " + expected);
      // 成功帧已归还底盘。此前必须在终点持续请求零速度，不能沿用过期的速度日志。
      if (frame == done) break;
      assertTrue(frame.flag("RealOutputs/Auto/Clamped"), "轨迹进度未到终点 " + frame.time());
      assertEquals("Velocity", frame.output("Drive/Request"), summary(frame));
      var request = frame.velocity("RealOutputs/Drive/RequestedVelocity");
      assertTrue(
          request.vx == 0 && request.vy == 0 && request.omega == 0,
          () -> frame.time() + " s 终点仍请求运动 " + request);
    }
    System.out.printf("%.3f–%.3f s 终点主动停车%n", window.getFirst().time(), done.time());
  }

  private static boolean settled(Frame frame, Pose2d expected) {
    return PoseError.between(frame.pose("RobotState/Pose/FusedPose"), expected).withinTolerance()
        && stopped(frame.velocity("Drive/State/Velocity"));
  }

  private static boolean stopped(ChassisVelocities velocity) {
    return Math.hypot(velocity.vx, velocity.vy) <= SETTLE_SPEED_METERS_PER_SECOND
        && Math.abs(velocity.omega) <= SETTLE_OMEGA_RADIANS_PER_SECOND;
  }

  private static void checkParking(List<Frame> parking) {
    double last = parking.getLast().time();
    assertTrue(last - parking.getFirst().time() > 0.2, "缺少停车后的观测");
    for (Frame frame : parking) assertEquals("Idle", frame.output("Drive/Request"), summary(frame));

    checkStopped(parking);
  }

  public static void checkStopped(List<Frame> frames) {
    var tail = stableWindow(frames);
    checkStopped(tail, "Drive/State/Velocity");
    checkStopped(tail, "RealOutputs/Simulation/TrueVelocity");
  }

  // 从各段的最后一帧往前取足稳定时长，不借用相邻阶段的数据。
  private static List<Frame> stableWindow(List<Frame> frames) {
    double last = frames.getLast().time();
    int start = frames.size() - 1;
    while (last - frames.get(start).time() < SETTLE_STABLE_SECONDS) {
      assertTrue(start > 0, "缺少完整的停车窗口，结束时刻 " + last + " s");
      double gap = frames.get(start).time() - frames.get(start - 1).time();
      assertTrue(gap > 0 && gap < SETTLE_STABLE_SECONDS, "停车窗口时间戳异常，间隔 " + gap + " s");
      start--;
    }
    return frames.subList(start, frames.size());
  }

  private static void checkStopped(List<Frame> tail, String key) {
    double maxSpeed = 0;
    double maxOmega = 0;
    for (Frame frame : tail) {
      var velocity = frame.velocity(key);
      assertTrue(stopped(velocity), () -> frame.time() + " s 停车后仍在运动 " + key + " " + velocity);
      maxSpeed = Math.max(maxSpeed, Math.hypot(velocity.vx, velocity.vy));
      maxOmega = Math.max(maxOmega, Math.abs(velocity.omega));
    }
    System.out.printf(
        "%.3f–%.3f s %s 峰值 %.4f m/s，%.4f rad/s%n",
        tail.getFirst().time(), tail.getLast().time(), key, maxSpeed, maxOmega);
  }

  private record PoseError(double meters, double radians) {
    static PoseError between(Pose2d actual, Pose2d expected) {
      return new PoseError(
          actual.getTranslation().getDistance(expected.getTranslation()),
          Math.abs(actual.getRotation().minus(expected.getRotation()).getRadians()));
    }

    boolean withinTolerance() {
      return meters <= SETTLE_POSITION_METERS && radians <= SETTLE_ANGLE_RADIANS;
    }
  }

  // 检查整个观察期。即使越界也先记录峰值和末帧，方便区分短暂偏离与持续偏差。
  private static void checkParkedPose(List<Frame> parking, Pose2d expected, String key) {
    double maxDistance = 0;
    double maxAngle = 0;
    String firstViolation = null;
    for (Frame frame : parking) {
      var error = PoseError.between(frame.pose(key), expected);
      assertTrue(
          Double.isFinite(error.meters()) && Double.isFinite(error.radians()),
          () -> frame.time() + " s 无效位姿 " + key);
      if (frame == parking.getFirst() || frame == parking.getLast()) {
        System.out.printf(
            "%.3f s %s 误差 %.4f m，%.3f°%n",
            frame.time(), key, error.meters(), Math.toDegrees(error.radians()));
      }
      if (firstViolation == null && !error.withinTolerance()) {
        firstViolation =
            String.format(
                "%.3f s %s 停车观察期首次超出终点容差，%.4f m，%.3f°",
                frame.time(), key, error.meters(), Math.toDegrees(error.radians()));
      }
      maxDistance = Math.max(maxDistance, error.meters());
      maxAngle = Math.max(maxAngle, error.radians());
    }
    System.out.printf("%s 停车误差峰值 %.4f m，%.3f°%n", key, maxDistance, Math.toDegrees(maxAngle));
    if (firstViolation != null) fail(firstViolation);
  }
}
