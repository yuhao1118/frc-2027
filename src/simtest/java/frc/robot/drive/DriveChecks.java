// 用手柄输入、实际运动和调度事件检查接管、重按与断连。
// 每次禁用后底盘也应回到 Idle，这项单独用于所有整车场景。
package frc.robot.drive;

import static frc.robot.support.SimLog.find;
import static org.junit.jupiter.api.Assertions.*;

import frc.robot.support.SimLog;
import frc.robot.support.SimLog.Frame;

public final class DriveChecks {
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
