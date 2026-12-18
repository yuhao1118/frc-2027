// 按本次使能后的 FollowTrajectory 验证成功或取消。蓝方练习路线的预期终点由测试给出。
// 完成前检查到位，释放底盘后看轮程与模型是否停下，位姿偏差单独报告。
package frc.robot.auto;

import static frc.robot.pathplanning.TrajectoryConstants.*;
import static frc.robot.support.SimLog.find;
import static org.junit.jupiter.api.Assertions.*;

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
      case "straight" -> new Pose2d(4, 2, new Rotation2d());
      case "arc" -> new Pose2d(4, 3, new Rotation2d(1));
      default -> throw new IllegalArgumentException("未约定蓝方终点 " + route);
    };
  }

  public static void finish(SimLog run, String route) {
    int moving = checkStart(run, route);
    var active = run.active();
    int end = find(active, moving, "路线终态", frame -> !"RUNNING".equals(frame.output("Auto/Result")));
    Frame done = active.get(end);
    assertEquals("SUCCESS", done.output("Auto/Result"), summary(done));
    assertTrue(done.event("FollowTrajectory", "FINISH"), "成功时缺少 FollowTrajectory 结束事件");

    Pose2d expected = expectedBlueEndpoint(route);
    System.out.printf(
        "%s 蓝方预期终点 (%.3f m, %.3f m, %.3f rad)%n",
        route, expected.getX(), expected.getY(), expected.getRotation().getRadians());
    checkReportedTarget(route, expected, done.pose("Auto/TargetPose"));
    var parking = active.subList(end, active.size());
    reportPoseErrors(parking, expected, "RobotState/Pose/FusedPose");
    reportPoseErrors(parking, expected, "Simulation/GroundTruth");
    checkSettled(route, active, end, expected);
    checkParking(parking);
  }

  public static void cancel(SimLog run, String route) {
    checkStart(run, route);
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

  private static int checkStart(SimLog run, String route) {
    run.checkMode("AUTONOMOUS", route);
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

  private static void checkSettled(String route, List<Frame> active, int end, Pose2d expected) {
    Frame done = active.get(end);
    assertTrue(
        settled(done, expected),
        () ->
            route + " 未在预期终点停稳，预期 " + expected + "，估计位姿 " + done.pose("RobotState/Pose/FusedPose"));
    int stable = end;
    while (stable > 0 && settled(active.get(stable - 1), expected)) stable--;
    double duration = done.time() - active.get(stable).time();
    assertTrue(duration >= SETTLE_STABLE_SECONDS, "连续稳定仅 " + duration + " s");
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

    // 从禁用前最后一帧往前取足稳定时长，不能借用禁用后或完成前的数据。
    int start = parking.size() - 1;
    while (start > 0 && last - parking.get(start).time() < SETTLE_STABLE_SECONDS) {
      double gap = parking.get(start).time() - parking.get(start - 1).time();
      assertTrue(gap > 0 && gap < SETTLE_STABLE_SECONDS, "停车窗口时间戳异常，间隔 " + gap + " s");
      start--;
    }
    assertTrue(start > 0, "完成后没有完整的停车窗口");
    var tail = parking.subList(start, parking.size());
    checkStopped(tail, "Drive/State/Velocity");
    checkStopped(tail, "RealOutputs/Simulation/TrueVelocity");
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

  // 命令完成后已交还底盘。停车速度必须达标，位姿是否仍在原容差内单独说明。
  private static void reportPoseErrors(List<Frame> parking, Pose2d expected, String key) {
    double maxDistance = 0;
    double maxAngle = 0;
    boolean warned = false;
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
      if (!warned && !error.withinTolerance()) {
        System.out.printf(
            "告警 %.3f s %s 停车观察期首次超出终点容差，%.4f m，%.3f°%n",
            frame.time(), key, error.meters(), Math.toDegrees(error.radians()));
        warned = true;
      }
      maxDistance = Math.max(maxDistance, error.meters());
      maxAngle = Math.max(maxAngle, error.radians());
    }
    System.out.printf("%s 停车误差峰值 %.4f m，%.3f°%n", key, maxDistance, Math.toDegrees(maxAngle));
  }
}
