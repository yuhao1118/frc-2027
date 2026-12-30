// 用手柄输入、实际运动和调度事件检查接管、重按与断连。
// 每次禁用后底盘也应回到 Idle，这项单独用于所有整车场景。
package frc.robot.drive;

import static frc.robot.support.SimLog.find;
import static org.junit.jupiter.api.Assertions.*;

import frc.robot.support.SimLog;
import frc.robot.support.SimLog.Frame;
import java.util.Arrays;

public final class DriveChecks {
  public static void endurance(SimLog run) {
    run.checkMode("TELEOPERATED", "Teleop");
    var frames = run.active();
    assertTrue(frames.getLast().time() - frames.getFirst().time() >= 60);
    assertTrue(frames.stream().filter(f -> f.modelSpeed() > 1).count() > 4000, "行驶样本不足");

    for (String key : new String[] {"SolveMs", "NativeMs"}) {
      double[] values =
          frames.stream()
              .flatMapToDouble(
                  f -> Arrays.stream(f.numbers("RealOutputs/Simulation/Physics/" + key)))
              .sorted()
              .toArray();
      assertTrue(values.length > 10000, "设备回调不足");
      double p95 = values[(int) Math.ceil(values.length * .95) - 1];
      System.out.printf(
          "%s 共 %d 批，P95 %.3f ms，最大 %.3f ms%n", key, values.length, p95, values[values.length - 1]);
      assertTrue(p95 < 5, key + " 超过设备回调周期");
    }

    var cycles =
        frames.stream()
            .mapToDouble(f -> f.number("RealOutputs/LoggedOpModeRobot/FullCycleMS"))
            .sorted()
            .toArray();
    System.out.printf(
        "主循环 P95 %.3f ms，最大 %.3f ms，超 10 ms 共 %d 帧%n",
        cycles[(int) Math.ceil(cycles.length * .95) - 1],
        cycles[cycles.length - 1],
        Arrays.stream(cycles).filter(t -> t > 10).count());
  }

  public static void stoppedAfterDisable(SimLog run) {
    assertEquals("Idle", run.after().getLast().output("Drive/Request"), "禁用后底盘未停");
  }

  public static void overrideAndDisconnect(SimLog run) {
    run.checkMode("TELEOPERATED", "Teleop");
    var active = run.active();
    int drive =
        find(
            active,
            0,
            "手柄前推与行驶",
            f ->
                f.flag("Driver/Connected")
                    && f.number("Driver/Forward") > 0.3
                    && "Velocity".equals(f.output("Drive/Request"))
                    && f.modelSpeed() > 0.1);
    int center =
        find(
            active,
            drive,
            "手柄回中",
            f -> f.flag("Driver/Connected") && f.number("Driver/Forward") == 0);
    int start = find(active, center, "侧向对齐", DriveChecks::alignmentStarted);
    int manual =
        find(
            active,
            start,
            "主动接管",
            f ->
                f.flag("Driver/LateralAlign")
                    && Math.abs(f.number("Driver/Turn")) > 0.15
                    && f.output("Assist/Result").equals("MANUAL_OVERRIDE"));
    int release = find(active, manual, "释放按键", f -> !f.flag("Driver/LateralAlign"));

    assertTrue(active.get(release).time() - active.get(manual).time() > 0.2, "没有持续按住");

    for (Frame f : active.subList(manual, release)) {
      assertEquals("MANUAL_OVERRIDE", f.output("Assist/Result"));
      assertFalse(f.event("Align/LATERAL", "INITIALIZE"), "未释放即重启");
    }

    int restart = find(active, release, "重新对齐", DriveChecks::alignmentStarted);
    int unplug = find(active, restart, "断连", f -> !f.flag("Driver/Connected"));

    find(
        active,
        unplug,
        "断连停车",
        f ->
            "Idle".equals(f.output("Drive/Request"))
                && "CANCELLED".equals(f.output("Assist/Result")));
    int straight =
        find(
            active,
            unplug,
            "重新前推",
            f -> f.flag("Driver/Connected") && f.number("Driver/Forward") > .4);
    int both =
        find(
            active,
            straight,
            "同时按 Start 与 LB",
            f -> f.flag("Driver/ResetForward") && f.flag("Driver/RobotRelative"));
    int released =
        find(
            active,
            both,
            "释放两键",
            f -> !f.flag("Driver/ResetForward") && !f.flag("Driver/RobotRelative"));
    int stop = find(active, released, "回中停车", f -> f.number("Driver/Forward") == 0);
    var from = active.get(straight).pose("Simulation/GroundTruth");
    var to = active.get(stop).pose("Simulation/GroundTruth");

    assertTrue(Math.abs(from.getRotation().getSin()) > .45, "车头与场地前方没有明显夹角 " + from);

    for (Frame f : active.subList(straight, stop)) {
      assertFalse(f.event("ResetForward", "INITIALIZE"));
      assertFalse(f.event("RequestResetForward", "INITIALIZE"));
      assertFalse(f.event("TeleopDrive", "INTERRUPT"));
      assertEquals("Velocity", f.output("Drive/Request"));
      var request =
          f.velocity("RealOutputs/Drive/RequestedVelocity")
              .toFieldRelative(f.pose("RobotState/Pose/FusedPose").getRotation());
      assertTrue(request.vx < -.5);
      assertEquals(0, request.vy, 1e-6);
    }

    assertTrue(from.getX() - to.getX() > .45, "场地前向位移不足 " + from + " -> " + to);
    assertEquals(from.getY(), to.getY(), .1, "按键改变了行进方向");
    System.out.printf(
        "车头 %.1f°，前推场地位移 (%.3f, %.3f) m%n",
        from.getRotation().getDegrees(), to.getX() - from.getX(), to.getY() - from.getY());
    System.out.printf(
        "接管 %.3f，重按 %.3f，断连 %.3f s%n",
        active.get(manual).time(), active.get(restart).time(), active.get(unplug).time());
  }

  private static boolean alignmentStarted(Frame f) {
    return f.flag("Driver/LateralAlign")
        && f.event("Align/LATERAL", "INITIALIZE")
        && f.output("Assist/Result").equals("RUNNING");
  }
}
