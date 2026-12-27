// 只评持续给油的那段。分别回答何时受阻、最后有没有越过坡，倒车单看能否恢复轮载。
// 低梁可能靠惯性滑过去，高梁也可能先擦到低于车梁的角板。不按安装值预设结论。
package frc.robot.drive;

import static org.junit.jupiter.api.Assertions.*;

import java.util.Arrays;
import java.util.List;
import org.frcsim.physics.Ramp;
import practice.Obstacles;

final class ClearanceChecks {
  private ClearanceChecks() {}

  static void verify(List<RampStep> steps) {
    int start = 0;

    while (start < steps.size() && steps.get(start).frame().number("Driver/Forward") < .1) {
      start++;
    }

    int end = start;

    while (end < steps.size() && steps.get(end).frame().number("Driver/Forward") > .1) {
      end++;
    }

    assertTrue(end < steps.size() && end > start, "未见前进后回中");
    var forward = steps.subList(start, end);
    assertEquals(9.2, forward.size() * RampStep.STEP, .05, "给油时长变化");
    assertTrue(
        forward.stream().allMatch(s -> Math.abs(s.frame().number("Driver/Forward") - .415) < 1e-5));
    var attempt = steps.subList(end, steps.size());
    assertTrue(attempt.stream().anyMatch(s -> s.frame().number("Driver/Forward") < -.4), "缺少倒车");
    assertTrue(forward.stream().anyMatch(s -> s.rampWheels() != 0), "未到坡面");
    var loaded = forward.stream().filter(q -> q.bodyImpulse() > 1e-6).toList();
    boolean blocked = blocked(forward);
    boolean passed = cleared(forward);
    String outcome = "途中";

    if (passed) {
      outcome = "无擦碰通过";

      if (!loaded.isEmpty()) {
        outcome = "擦底通过";
      }
    }

    var last = forward.getLast();
    System.out.printf(
        "前推结束 %s，持续托底 %b，硬件接触 %.4f s，x=%.4f m，回中倒退后 x=%.4f m 掩码 %d%n",
        outcome,
        blocked,
        loaded.size() * RampStep.STEP,
        last.center().getX(),
        steps.getLast().center().getX(),
        steps.getLast().mask());
  }

  private static boolean cleared(List<RampStep> forward) {
    var bump = Obstacles.BUMP;
    int count = 0;

    for (var s : forward) {
      // 用整个保险杠的西缘留足所有轮和梁的空间。
      double yaw = s.pose().getRotation().getZ();
      double west = s.center().getX() - .45 * (Math.abs(Math.cos(yaw)) + Math.abs(Math.sin(yaw)));

      if (s.level()
          && s.bodyImpulse() <= 1e-6
          && s.rampWheels() == 0
          && west > bump.x() + bump.length() / 2) {
        count++;
      } else {
        count = 0;
      }

      if (count * RampStep.STEP >= .20) {
        return true;
      }
    }

    return false;
  }

  private static boolean blocked(List<RampStep> forward) {
    double weight =
        forward.getFirst().frame().number("RealOutputs/Simulation/Physics/MassKg") * 9.81;
    int width = (int) Math.round(.50 / RampStep.STEP);

    for (int i = width; i < forward.size(); i++) {
      var last = forward.get(i);

      if (!close(forward.get(i - width), last)) {
        continue;
      }

      var span = forward.subList(i - width, i + 1);
      double load = 0;
      int faces = 0;
      boolean driving = true;

      for (int j = 1; j <= width; j++) {
        var s = span.get(j);
        var f = s.frame();
        load += s.lift();
        faces |= s.bodyFaces();

        if (!f.output("Drive/Request").equals("Velocity")
            || f.velocity("RealOutputs/Drive/ExecutableVelocity").vx <= .05
            || !f.output("RobotState/Power/Profile").equals("NORMAL")) {
          driving = false;
        }
      }

      // load 累加的是车底向上的冲量。除以同一段时间内的重力冲量，才是车底分担的车重比例。
      double share = load / (.50 * weight);

      if (!driving
          || share < .30
          || (faces & Ramp.SIDE) != 0
          || (faces & (Ramp.SLOPE | Ramp.CREST)) == 0) {
        continue;
      }
      if (!withinLimit(span)) {
        continue;
      }

      int mask = 0;

      for (var s : span) {
        mask |= s.mask();
      }

      var speed = last.frame().numbers("RealOutputs/Simulation/Physics/WheelSpeed");
      System.out.printf(
          "持续受阻 %.4f–%.4f s，x=%.4f m，车底承重 %.1f%%，窗口内有支撑的轮掩码 %d，末轮速 %s rad/s%n",
          span.getFirst().time(),
          last.time(),
          last.center().getX(),
          100 * share,
          mask,
          Arrays.toString(speed));
      return true;
    }

    return false;
  }

  private static boolean withinLimit(List<RampStep> span) {
    for (int i = 0; i < span.size(); i++) {
      for (int j = i + 1; j < span.size(); j++) {
        if (!close(span.get(i), span.get(j))) {
          return false;
        }
      }
    }

    return true;
  }

  private static boolean close(RampStep a, RampStep b) {
    return Math.hypot(a.center().getX() - b.center().getX(), a.center().getY() - b.center().getY())
        <= .05;
  }
}
