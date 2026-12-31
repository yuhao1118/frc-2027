// 共用升梯判据，用实际驾驶站边沿和三米线区分动作完成与电源结果。
// 负载以电机实际取电为准。只有同时达到行车和升梯目标，才比较相同工作的耗电。
package frc.robot.power;

import static frc.robot.power.BatteryChecks.KEY;
import static frc.robot.support.SimLog.find;
import static org.junit.jupiter.api.Assertions.*;

import combata.world.WorldOptions;
import combata.world.WorldOptions.Exercise;
import frc.robot.drive.ArenaChecks;
import frc.robot.elevator.ElevatorChecks;
import frc.robot.subsystems.vision.VisionIOInputsAutoLogged;
import frc.robot.support.SimLog;
import frc.robot.support.SimLog.Frame;
import java.util.Arrays;
import java.util.List;
import java.util.Locale;

public final class PowerChecks {
  private static final String PROFILE = "RobotState/Power/Profile";
  private static final String INTENT = "RobotState/Power/Intent";

  private PowerChecks() {}

  public static void interrupted(SimLog run) {
    run.checkMode("TELEOPERATED", "Teleop");
    var first = run.active().getFirst();
    var start = WorldOptions.read(Exercise.POWER_CYCLE).initialPose();

    assertEquals(
        0, ArenaChecks.truth(first).getTranslation().getDistance(start.getTranslation()), .01);
    var moving = run.active().getLast();
    assertTrue(moving.number("Driver/Forward") > .40);
    assertTrue(moving.modelSpeed() > .1);
    assertTrue(ArenaChecks.truth(first).getX() - ArenaChecks.truth(moving).getX() > .04);
    var disabled = run.after().getFirst();
    assertFalse(disabled.flag("DriverStation/Enabled"));
    assertEquals("Idle", disabled.output("Drive/Request"));
    assertTrue(run.after().getLast().modelSpeed() < .10);
    checkContinuity(run.active(), run.after());
  }

  public static void resumed(SimLog run) {
    run.checkMode("TELEOPERATED", "Teleop");
    var frames = run.active();
    var last = frames.getLast();

    checkContinuity(run.before(), frames);
    assertTrue(ArenaChecks.truth(frames.getFirst()).getX() < 6.219, "禁用前的行程丢失");
    assertTrue(ArenaChecks.truth(last).getX() < 5.159, "再次加速未前进");
    assertTrue(last.modelSpeed() < .10);
  }

  // 移动中禁用仍会滑行。车身、轮程和陀螺连续，切换前曝光的图像也要照常交付。
  private static void checkContinuity(List<Frame> before, List<Frame> after) {
    var previous = before.getLast();
    var next = after.getFirst();
    double gap =
        ArenaChecks.truth(previous)
            .getTranslation()
            .getDistance(ArenaChecks.truth(next).getTranslation());

    assertTrue(gap < .10, "车身位置跳变");
    assertNull(next.data().get("RealOutputs/Drive/PoseReset"));

    for (String key :
        List.of("Drive/State/SampleDriveRotorRotations", "Drive/State/SampleYawRadians")) {
      var old = near(before.reversed(), key, next.time());
      var fresh = near(after, key, next.time());

      if (key.endsWith("YawRadians")) {
        assertEquals(old[old.length - 1], fresh[0], .03);
      } else {
        for (int i = 0; i < 4; i++) {
          // 两端都已前进，逐轮核对转子保留累计圈数和方向。
          double turns = old[old.length - 4 + i];
          assertTrue(Math.abs(turns) > 1);
          assertTrue(fresh[i] * Math.signum(turns) >= Math.abs(turns) - .10);
        }
      }
    }

    var raw = new VisionIOInputsAutoLogged();

    for (var f : after) {
      if (f.time() - next.time() > .2) {
        break;
      }

      raw.fromLog(f.data().getSubtable("Vision/Frames"));

      for (var shot : raw.measurements) {
        if (shot.captureTime() < next.time() && shot.publishTime() > next.time()) {
          System.out.printf(
              "曝光 %.4f s < 切换 %.4f s < 送达 %.4f s，车身位移 %.4f m%n",
              shot.captureTime(), next.time(), shot.publishTime(), gap);
          return;
        }
      }
    }

    fail("切换前曝光的图像没有在切换后到达");
  }

  private static double[] near(List<Frame> frames, String key, double time) {
    for (var frame : frames) {
      if (Math.abs(frame.time() - time) > .05) {
        break;
      }

      var samples = frame.numbers(key);

      if (samples.length > 0) {
        return samples;
      }
    }

    return fail("切换附近缺少样本 " + key);
  }

  public static void compare(SimLog run) {
    var frames = run.active();
    var last = frames.getLast();
    int start = find(frames, 0, "全推", f -> f.number("Driver/Forward") > .95);
    int up = find(frames, 0, "按上", f -> f.flag("Driver/DpadUp"));
    int release = find(frames, start, "前进回中", f -> Math.abs(f.number("Driver/Forward")) < .01);
    int released = find(frames, up, "松开十字键", f -> !f.flag("Driver/DpadUp"));
    var from = frames.get(start);
    String timing = System.getProperty("frc.sim.loadTiming", "together");
    var launch = ArenaChecks.truth(from);

    assertEquals(7.009, launch.getX(), .02);
    assertEquals(3.0215, launch.getY(), .02);
    assertEquals(1, frames.get(release).time() - from.time(), .045, "前进输入时长");
    assertEquals(.12, frames.get(released).time() - frames.get(up).time(), .035, "上升按键时长");

    if (timing.equals("together")) {
      assertEquals(start, up);
    } else {
      assertEquals(release, up);
    }

    assertEquals(0, last.integer("RealOutputs/Simulation/Arena/ContactCount"));
    assertTrue(last.modelSpeed() < .10);
    int upper = ElevatorChecks.moveUp(run);
    int line = find(frames, start, "车心前进三米", f -> ArenaChecks.truth(f).getX() <= 4.009);
    int done = Math.max(line, upper);

    // 严重保护需先退到节电档再恢复正常，每级连续健康 2 s。留足两级恢复时间，再观察半秒。
    assertTrue(last.time() - frames.get(done).time() >= 4.5, "需要观察恢复");
    assertTrue(
        frames.subList(up, upper).stream().anyMatch(f -> f.output(INTENT).equals("ELEVATOR_UP")));
    var active = frames.subList(start, frames.size());
    var load = new Load(active);
    var at = frames.get(done);

    System.out.printf(
        Locale.ROOT,
        "供电 %s %s %s %s  到线 %.4f s，升梯 %.4f s，同时完成 %.4f s，停车 x=%.4f m，负载重叠 %.4f s%n",
        from.output("Simulation/Run/Battery"),
        from.output("Simulation/Run/Condition"),
        timing,
        from.integer("RealOutputs/Simulation/Run/Seed"),
        frames.get(line).time() - from.time(),
        frames.get(upper).time() - from.time(),
        at.time() - from.time(),
        ArenaChecks.truth(last).getX(),
        load.overlap);
    System.out.printf(
        Locale.ROOT,
        "电压 最低 %.5f V，低于 10.2 V 累计 %.5f s，低于 9.6 V 累计 %.5f s，底盘收到 %.5f V，电梯收到 %.5f V，保护缺测 %d 帧%n",
        load.low,
        load.underConserve,
        load.underCritical,
        load.driveVolts,
        load.liftVolts,
        load.missing);
    System.out.printf(
        Locale.ROOT,
        "电流 行走 %.3f A，转向 %.3f A，升梯 %.3f A，总峰 %.3f A，任务消耗 %.7f Ah / %.7f Wh，观察结束 %.7f Ah%n",
        load.drive,
        load.steer,
        load.lift,
        load.total,
        delta(from, at, "AmpHours"),
        delta(from, at, "WattHours"),
        delta(from, last, "AmpHours"));
    System.out.printf(
        Locale.ROOT,
        "任务支路 行走 %.7f Ah，转向 %.7f Ah，升梯 %.7f Ah，待机 %.7f Ah%n",
        use(from, at, 0, 4),
        use(from, at, 4, 8),
        use(from, at, 8, 10),
        use(from, at, 10, 11));

    if (from.data().get(KEY + "Charge") != null) {
      System.out.printf(
          Locale.ROOT,
          "全推初态 z=%.8f p=%.7f V，母线 %.6f V，电流 %.4f A%n",
          from.number(KEY + "Charge"),
          from.number(KEY + "SlowDropVolts"),
          from.number(KEY + "BusVolts"),
          from.number(KEY + "TotalAmps"));
    } else {
      System.out.printf(
          Locale.ROOT,
          "全推初态 母线 %.6f V，电流 %.4f A%n",
          from.number(KEY + "BusVolts"),
          from.number(KEY + "TotalAmps"));
    }

    profiles(active);
    assertTrue(load.drive > 5 && load.lift > 5, "未激发预定动作");

    if (!last.output(PROFILE).equals("NORMAL")) {
      System.out.println("观察结束仍未恢复  " + last.output("RobotState/Power/Reason"));
    }
  }

  private static double delta(Frame a, Frame b, String key) {
    return b.number(KEY + key) - a.number(KEY + key);
  }

  private static double use(Frame a, Frame b, int begin, int end) {
    double[] before = a.numbers(KEY + "DeviceAh");
    double[] after = b.numbers(KEY + "DeviceAh");
    double used = 0;

    for (int i = begin; i < end; i++) {
      used += after[i] - before[i];
    }

    return used;
  }

  private static void profiles(List<Frame> active) {
    double start = active.getFirst().time();
    int begin = 0;

    while (begin < active.size()) {
      var first = active.get(begin);
      var profile = first.output(PROFILE);
      int end = begin + 1;

      while (end < active.size() && profile.equals(active.get(end).output(PROFILE))) {
        end++;
      }

      // 第 k 周期发布档位后，各 IO 的新目标最早出现在 k+1 的输入。
      double confirmed = -1;

      for (int j = begin + 1; j < active.size() && j <= end; j++) {
        var frame = active.get(j);

        if (confirmed(frame, "Drive/State/", 8) && confirmed(frame, "Elevator/Inputs/", 2)) {
          confirmed = frame.time() - start;
          break;
        }
      }

      System.out.printf(
          Locale.ROOT,
          "配电 %.4f s %s %s，全部限流确认 %.4f s%n",
          first.time() - start,
          profile,
          first.output("RobotState/Power/Reason"),
          confirmed);
      begin = end;
    }
  }

  private static boolean confirmed(Frame frame, String key, int count) {
    var target = frame.numbers(key + "LimitTargetAmps");
    var actual = frame.numbers(key + "LimitConfirmedAmps");

    assertEquals(count, target.length);
    assertEquals(count, actual.length);

    for (int i = 0; i < count; i++) {
      if (!Double.isFinite(target[i]) || target[i] != actual[i]) {
        return false;
      }
    }

    return true;
  }

  // 一帧电压一直保持到下一次母线写入。两路同时高于 5 A 才记为明显重叠。
  private static final class Load {
    private double low = Double.POSITIVE_INFINITY;
    private double driveVolts = Double.POSITIVE_INFINITY;
    private double liftVolts = Double.POSITIVE_INFINITY;
    private double underConserve, underCritical, overlap;
    private double drive, steer, lift, total;
    private int missing;

    Load(List<Frame> frames) {
      double criticalSince = Double.NaN;
      for (int i = 0; i < frames.size(); i++) {
        var f = frames.get(i);
        double dt = 0;

        if (i + 1 < frames.size()) {
          dt = delta(f, frames.get(i + 1), "WrittenAt");
        }

        var volts = f.numbers(KEY + "DeliveredVolts");
        driveVolts = Math.min(driveVolts, Arrays.stream(volts, 0, 8).min().orElseThrow());
        liftVolts = Math.min(liftVolts, Math.min(volts[8], volts[9]));
        double v = f.number(KEY + "BusVolts");
        low = Math.min(low, v);

        if (v < 10.2) {
          underConserve += dt;
        }
        if (v < 9.6) {
          underCritical += dt;
        }

        // 母线压降按物理步累计，保护按控制器实际读到的电压连续计时。
        double voltage = f.number("RealOutputs/RobotState/Power/VoltageVolts");
        if (voltage > 0 && voltage < 9.6) {
          if (Double.isNaN(criticalSince)) {
            criticalSince = f.time();
          }
          if (f.time() >= criticalSince + 1) {
            assertEquals("CRITICAL", f.output(PROFILE), "连续低于 9.6 V 满 1 秒必须保护");
          }
        } else {
          criticalSince = Double.NaN;
        }

        if (f.flag("RealOutputs/RobotState/Power/MissingInputs")) {
          missing++;
        }

        double d = f.number(KEY + "DriveAmps"), e = f.number(KEY + "ElevatorAmps");

        if (d > 5 && e > 5) {
          overlap += dt;
        }

        drive = Math.max(drive, d);
        lift = Math.max(lift, e);
        steer = Math.max(steer, f.number(KEY + "SteerAmps"));
        total = Math.max(total, f.number(KEY + "TotalAmps"));
      }
    }
  }
}
