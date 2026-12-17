// 按本次使能后的 FollowTrajectory 验证运行、取消或成功。
// 控制用估计位姿和轮程速度。模型真值独立报告，不混用两份位置。
package acceptance;

import static acceptance.SimLog.find;
import static frc.robot.pathplanning.TrajectoryConstants.*;
import static org.junit.jupiter.api.Assertions.*;

import acceptance.SimLog.Frame;
import org.wpilib.math.geometry.Pose2d;

final class AutoChecks {
  private static int start(SimLog run, String route) {
    run.checkMode("AUTONOMOUS", route);
    var a = run.active();
    int init = find(a, 0, "初始化 FollowTrajectory", f -> f.event("FollowTrajectory", "INITIALIZE"));
    var first = a.get(init);
    assertEquals(route, first.output("Auto/Name"));
    assertEquals("RUNNING", first.output("Auto/Result"), first.summary());
    assertEquals(0, first.number("RealOutputs/Auto/Phase"), "本次路线未从起点开始");
    return find(
        a,
        init,
        "路线推进和实际运动",
        f ->
            "Velocity".equals(f.output("Drive/Request"))
                && f.number("RealOutputs/Auto/Phase") > 0
                && f.speed() > SETTLE_SPEED_METERS_PER_SECOND);
  }

  static void cancel(SimLog run, String route) {
    start(run, route);
    assertEquals("RUNNING", run.active().getLast().output("Auto/Result"));
    var d = run.after();
    int cancelled =
        find(
            d,
            0,
            "取消",
            f ->
                f.event("FollowTrajectory", "INTERRUPT")
                    && "CANCELLED".equals(f.output("Auto/Result")));
    for (Frame f : d.subList(cancelled, d.size())) {
      assertEquals("Idle", f.output("Drive/Request"), f.summary());
      assertFalse(f.event("FollowTrajectory", "INITIALIZE"));
    }
    System.out.printf("取消后速度 %.3f → %.3f m/s%n", d.getFirst().speed(), d.getLast().speed());
    assertTrue(d.getLast().speed() <= SETTLE_SPEED_METERS_PER_SECOND, "禁用后模型仍在运动");
  }

  static void finish(SimLog run, String route) {
    int moving = start(run, route);
    var a = run.active();
    int end = find(a, moving, "路线终态", f -> !"RUNNING".equals(f.output("Auto/Result")));
    Frame done = a.get(end);
    Pose2d target = done.pose("Auto/TargetPose");
    report(done, target);
    report(a.getLast(), target);
    assertEquals("SUCCESS", done.output("Auto/Result"), done.summary());
    assertTrue(done.event("FollowTrajectory", "FINISH"));
    assertEquals("Idle", done.output("Drive/Request"));
    assertTrue(a.getLast().time() - done.time() > 0.2, "缺少停车后的观测");
    for (Frame f : a.subList(end, a.size()))
      assertEquals("Idle", f.output("Drive/Request"), f.summary());
    int stable = end;
    while (stable > 0 && settled(a.get(stable - 1), target)) stable--;
    assertTrue(settled(done, target));
    double duration = done.time() - a.get(stable).time();
    assertTrue(duration >= SETTLE_STABLE_SECONDS, "连续稳定仅 " + duration + " s");
  }

  private static boolean settled(Frame f, Pose2d target) {
    var pose = f.pose("RobotState/Pose/FusedPose");
    var v = f.velocity("Drive/State/Velocity");
    return pose.getTranslation().getDistance(target.getTranslation()) <= SETTLE_POSITION_METERS
        && Math.abs(pose.getRotation().minus(target.getRotation()).getRadians())
            <= SETTLE_ANGLE_RADIANS
        && Math.hypot(v.vx, v.vy) <= SETTLE_SPEED_METERS_PER_SECOND
        && Math.abs(v.omega) <= SETTLE_OMEGA_RADIANS_PER_SECOND;
  }

  private static void report(Frame frame, Pose2d target) {
    var v = frame.velocity("Drive/State/Velocity");
    System.out.printf(
        "%.3f s 线速度 %.3f m/s，角速度 %.3f rad/s%n", frame.time(), Math.hypot(v.vx, v.vy), v.omega);
    for (String key : new String[] {"RobotState/Pose/FusedPose", "Simulation/GroundTruth"}) {
      Pose2d pose = frame.pose(key);
      System.out.printf(
          "%.3f s %s 误差 %.4f m, %.3f°%n",
          frame.time(),
          key,
          pose.getTranslation().getDistance(target.getTranslation()),
          Math.abs(pose.getRotation().minus(target.getRotation()).getDegrees()));
    }
  }
}
