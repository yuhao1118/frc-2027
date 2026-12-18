// 按本次使能后的 FollowTrajectory 验证成功或取消。蓝方练习路线的预期终点由测试给出。
// 用估计位姿和轮程速度判断是否停稳，模型真值独立报告。
package frc.robot.auto;

import static frc.robot.pathplanning.TrajectoryConstants.*;
import static frc.robot.support.SimLog.find;
import static org.junit.jupiter.api.Assertions.*;

import frc.robot.support.SimLog;
import frc.robot.support.SimLog.Frame;
import java.util.List;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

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
    report(done, expected);
    report(active.getLast(), expected);
    checkSettled(route, active, end, expected);

    assertTrue(active.getLast().time() - done.time() > 0.2, "缺少停车后的观测");
    for (Frame frame : active.subList(end, active.size()))
      assertEquals("Idle", frame.output("Drive/Request"), summary(frame));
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
    var pose = frame.pose("RobotState/Pose/FusedPose");
    var velocity = frame.velocity("Drive/State/Velocity");
    return pose.getTranslation().getDistance(expected.getTranslation()) <= SETTLE_POSITION_METERS
        && Math.abs(pose.getRotation().minus(expected.getRotation()).getRadians())
            <= SETTLE_ANGLE_RADIANS
        && Math.hypot(velocity.vx, velocity.vy) <= SETTLE_SPEED_METERS_PER_SECOND
        && Math.abs(velocity.omega) <= SETTLE_OMEGA_RADIANS_PER_SECOND;
  }

  private static void report(Frame frame, Pose2d expected) {
    var velocity = frame.velocity("Drive/State/Velocity");
    System.out.printf(
        "%.3f s 线速度 %.3f m/s，角速度 %.3f rad/s%n",
        frame.time(), Math.hypot(velocity.vx, velocity.vy), velocity.omega);
    for (String key : new String[] {"RobotState/Pose/FusedPose", "Simulation/GroundTruth"}) {
      Pose2d pose = frame.pose(key);
      System.out.printf(
          "%.3f s %s 误差 %.4f m, %.3f°%n",
          frame.time(),
          key,
          pose.getTranslation().getDistance(expected.getTranslation()),
          Math.abs(pose.getRotation().minus(expected.getRotation()).getDegrees()));
    }
  }
}
