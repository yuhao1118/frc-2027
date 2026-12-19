// 以官方模型和驾驶站事件检查一次完整的受阻恢复。
// 暂停期间不推进参考或过门。解除、持续受阻和取消各自核对退出结果。
package frc.robot.auto;

import static frc.robot.pathplanning.TrajectoryConstants.*;
import static frc.robot.support.SimLog.find;
import static org.junit.jupiter.api.Assertions.*;

import frc.robot.support.SimLog;
import frc.robot.support.SimLog.Frame;
import java.util.List;

public final class RecoveryChecks {
  private static final String INHIBIT = "RealOutputs/Simulation/InhibitModules";
  private static final String PHASE = "RealOutputs/Auto/Phase";

  public static void brief(SimLog run) {
    var frames = run.active();
    int start = interruption(run);
    int end = find(frames, start, "解除干扰", f -> !f.flag(INHIBIT));
    assertTrue(frames.get(end).modelSpeed() < frames.get(start).modelSpeed() * .5);
    for (var f : frames) {
      String stage = f.output("Auto/Recovery");
      assertTrue(stage.equals("TRACKING") || stage.equals("CHECKING"), stage);
    }
    AutoChecks.finish(run, "recovery", "straight");
  }

  public static void release(SimLog run) {
    // 提前停车时先报告实际退出原因，避免只看到终点门计数不符。
    AutoChecks.finish(run, "recovery", "straight");
    int resume = checkRetry(run);
    var frames = run.active();
    var first = frames.get(resume);
    assertEquals("RESUMED", first.output("Auto/Recovery"));
    assertFalse(first.flag(INHIBIT));
    assertTrue(first.modelSpeed() > SETTLE_SPEED_METERS_PER_SECOND);
    var previous = frames.get(resume - 1);
    assertEquals(
        first.time() - previous.time(), first.number(PHASE) - previous.number(PHASE), 1e-6);
    assertEquals(1, frames.getLast().data().get("RealOutputs/Auto/GateIndex", -1L));
  }

  public static void blocked(SimLog run) {
    int exit = checkRetry(run);
    var frames = run.active();
    var stopped = frames.get(exit);
    assertEquals("NO_PROGRESS", stopped.output("Auto/Recovery"));
    assertTrue(stopped.flag(INHIBIT), "应在干扰解除前退出");
    assertTrue(stopped.event("FollowTrajectory", "FINISH"));
    for (Frame frame : frames.subList(exit, frames.size())) {
      assertEquals("Idle", frame.output("Drive/Request"));
      assertEquals("BLOCKED", frame.output("Auto/Reason"));
      assertEquals("FAULT", frame.output("Auto/Result"));
      assertEquals(0, frame.data().get("RealOutputs/Auto/GateIndex", -1L));
    }
    assertFalse(frames.getLast().flag(INHIBIT));
    assertTrue(frames.getLast().modelSpeed() <= SETTLE_SPEED_METERS_PER_SECOND);
  }

  public static void cancel(SimLog run) {
    assertEquals(run.active().size(), checkRetry(run));
    AutoChecks.cancel(run, "recovery", "straight");
    assertEquals("OFF", run.after().getFirst().output("Auto/Recovery"));
  }

  private static int interruption(SimLog run) {
    run.checkMode("AUTONOMOUS", "recovery");
    var frames = run.active();
    int start = find(frames, 0, "模块扰动", f -> f.flag(INHIBIT));
    assertTrue(frames.get(start).modelSpeed() > .5);
    assertEquals(1, frames.stream().filter(f -> f.event("FollowTrajectory", "INITIALIZE")).count());
    return start;
  }

  private static int checkRetry(SimLog run) {
    int start = interruption(run);
    List<Frame> frames = run.active();
    int suspect = find(frames, start, "候选", f -> f.output("Auto/Recovery").equals("CHECKING"));
    int pause = find(frames, suspect, "确认暂停", f -> f.output("Auto/Recovery").equals("PAUSED"));
    int retry = find(frames, pause, "尝试恢复", f -> f.output("Auto/Recovery").equals("RETRYING"));
    var anchor = frames.get(pause);
    assertTrue(anchor.time() - frames.get(suspect).time() >= RECOVERY_CONFIRM_SECONDS);
    assertTrue(frames.get(retry).time() - anchor.time() >= RECOVERY_PAUSE_SECONDS);
    int exit = retry;
    while (exit < frames.size() && frames.get(exit).output("Auto/Recovery").equals("RETRYING"))
      exit++;
    double peak = 0;
    for (int i = pause; i < exit; i++) {
      var f = frames.get(i);
      assertEquals(anchor.number(PHASE), f.number(PHASE));
      assertEquals(0, f.data().get("RealOutputs/Auto/GateIndex", -1L));
      if (i < retry) {
        assertEquals("Idle", f.output("Drive/Request"));
      } else {
        assertEquals("Velocity", f.output("Drive/Request"));
        var v = f.velocity("RealOutputs/Drive/RequestedVelocity");
        peak = Math.max(peak, Math.hypot(v.vx, v.vy));
        assertEquals(0, v.omega, 1e-6);
        assertTrue(v.vx > 0);
      }
    }
    assertTrue(peak > 0 && peak <= RECOVERY_RETRY_SPEED + 1e-6);
    assertTrue(frames.get(exit - 1).time() - anchor.time() < RECOVERY_TIMEOUT_SECONDS);
    for (var f : frames.subList(exit, frames.size())) {
      assertNotEquals("RETRYING", f.output("Auto/Recovery"));
    }
    System.out.printf(
        "暂停 %.3f s，重试 %.3f–%.3f s，参考 %.3f s，重试峰值 %.3f m/s%n",
        anchor.time(),
        frames.get(retry).time(),
        frames.get(exit - 1).time(),
        anchor.number(PHASE),
        peak);
    return exit;
  }
}
