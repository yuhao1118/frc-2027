// 四轮和车底同时离开后再核对弹道。进出接触的临界步不参与自由飞行计算。
// 以输入实际生效的主帧定位回中或停用，和轮速变化、重新承重分别对时。
package frc.robot.drive;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.support.SimLog;
import frc.robot.support.SimLog.Frame;
import java.util.Arrays;
import java.util.List;

final class FlightChecks {
  private FlightChecks() {}

  static void verify(List<RampStep> steps, SimLog run, String condition) {
    Frame change =
        switch (condition) {
          case "brake" -> release(run.active());
          case "disable" -> run.after().getFirst();
          default -> null;
        };

    int flights = 0;
    RampStep takeoff = null;
    RampStep finalStep = null;
    RampStep landing = null;
    int longestFlight = 0;
    int longest = 0;
    boolean inFlight = false;

    for (int i = 0; i < steps.size(); ) {
      var first = steps.get(i);

      if (!first.separated()) {
        i++;
        continue;
      }

      int start = i;

      while (i < steps.size() && steps.get(i).separated()) {
        i++;
      }

      int length = i - start;

      if (length * RampStep.STEP < .020) {
        longest = Math.max(longest, length);
        continue;
      }

      var last = steps.get(i - 1);

      for (var q : steps.subList(start, i)) {
        ballistic(first, q);
      }

      // 车底可能先于车轮落地，所以要分别找首次受支撑和首个车轮承重的时刻。
      int touch = i;

      while (touch < steps.size() && !steps.get(touch).supported()) {
        touch++;
      }

      assertTrue(touch < steps.size(), "离地后缺少落地记录");
      var land = steps.get(touch);
      int wheel = touch;

      while (wheel < steps.size() && steps.get(wheel).mask() == 0) {
        wheel++;
      }

      assertTrue(wheel < steps.size(), "落地后没有轮子承重");
      System.out.printf(
          "飞行 %.4f–%.4f s 共 %.1f ms，首落 %.4f s x=%.4f m，首轮 %.4f s 掩码 %d%n",
          first.time(),
          last.time(),
          length * 1000 * RampStep.STEP,
          land.time(),
          land.center().getX(),
          steps.get(wheel).time(),
          steps.get(wheel).mask());
      flights++;

      if (length > longestFlight) {
        longestFlight = length;
        takeoff = first;
        finalStep = last;
        landing = land;
      }

      if (change == null) {
        continue;
      }

      double time = change.number("RealOutputs/Simulation/Physics/Time");

      if (time < first.time() || time >= last.time()) {
        continue;
      }

      inFlight = true;
      assertTrue(first.frame().number("Driver/Forward") > .9);
      assertEquals("Velocity", first.frame().output("Drive/Request"));
      assertTrue(first.frame().velocity("RealOutputs/Drive/ExecutableVelocity").vx > 0);

      if (condition.equals("disable")) {
        assertFalse(change.flag("DriverStation/Enabled"));
        assertEquals("Idle", change.output("Drive/Request"));
        assertFalse(land.frame().flag("DriverStation/Enabled"));
      } else {
        assertEquals(0, change.number("Driver/Forward"), 1e-6);
        assertEquals(0, change.velocity("RealOutputs/Drive/RequestedVelocity").vx, 1e-6);
      }

      System.out.printf(
          "空中撤销 %.4f s %s，平均轮速 %.2f → %.2f rad/s，质心水平速度 %.3f → %.3f m/s%n",
          time,
          change.output("Drive/Request"),
          wheelSpeed(change),
          wheelSpeed(last.frame()),
          first.velocity().getX(),
          last.velocity().getX());
    }

    System.out.printf("完整腾空 %d 次，最长短暂离地 %.1f ms%n", flights, longest * 1000 * RampStep.STEP);

    if (change != null) {
      assertTrue(inFlight, "回中或停用未落在完整腾空内");
    }

    if (condition.equals("fast") || condition.equals("push")) {
      assertTrue(flights > 0, "未观测到连续 20 ms 完整腾空");
    }

    if (condition.equals("push")) {
      ImpactChecks.verify(run.active(), takeoff, finalStep, landing);
    }

    if (condition.equals("slow") || condition.equals("around")) {
      assertEquals(0, flights, "慢推或平路出现完整腾空");
    }
  }

  private static Frame release(List<Frame> frames) {
    int forward = SimLog.find(frames, 0, "向前全推", f -> f.number("Driver/Forward") > .9);
    return frames.get(SimLog.find(frames, forward, "全推后回中", f -> f.number("Driver/Forward") < .01));
  }

  private static double wheelSpeed(Frame f) {
    return Arrays.stream(f.numbers("RealOutputs/Simulation/Physics/WheelSpeed"))
        .average()
        .orElseThrow();
  }

  private static void ballistic(RampStep a, RampStep b) {
    var v = a.velocity();
    double dt = b.time() - a.time();

    assertEquals(v.getX(), b.velocity().getX(), 1e-6);
    assertEquals(v.getY(), b.velocity().getY(), 1e-6);
    assertEquals(v.getZ() - 9.81 * dt, b.velocity().getZ(), 1e-6);
    var travel = b.center().minus(a.center());
    assertEquals(v.getX() * dt, travel.getX(), 1e-6);
    assertEquals(v.getY() * dt, travel.getY(), 1e-6);
    assertEquals(v.getZ() * dt - 4.905 * dt * dt, travel.getZ(), .003);
  }
}
