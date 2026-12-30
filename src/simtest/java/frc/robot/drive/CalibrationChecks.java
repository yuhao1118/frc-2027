// 从实测轮组和车身真值复核定角、正反直行和停车，逐路核对反馈及采样时效。
// 中途禁用辨识时，核对动作次数、轴向、电压和停车事件。
package frc.robot.drive;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.support.SimLog;
import frc.robot.support.SimLog.Frame;
import java.util.List;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.kinematics.SwerveModuleVelocity;

public final class CalibrationChecks {
  private CalibrationChecks() {}

  public static void cancelled(SimLog run, String option, boolean steer) {
    run.checkMode("UTILITY", option);
    var active = run.active();
    assertEquals(
        1, active.stream().filter(f -> f.event("CharacterizeDrive", "INITIALIZE")).count());
    int first = SimLog.find(active, 0, "辨识开始", f -> "RUNNING".equals(f.output("SysId/Result")));

    for (var frame : active.subList(first, active.size())) {
      assertEquals("RUNNING", frame.output("SysId/Result"));
      assertEquals("SysId", frame.output("Drive/Request"));
      assertEquals("quasistatic-forward", frame.output("SysId/State"));
      assertEquals(steer, frame.flag("RealOutputs/SysId/Steer"));
      assertTrue(frame.number("RealOutputs/SysId/RequestedVolts") >= 0);
    }

    assertTrue(active.getLast().number("RealOutputs/SysId/RequestedVolts") > .1);

    for (var frame : run.after()) {
      assertEquals("CANCELLED", frame.output("SysId/Result"));
      assertEquals("none", frame.output("SysId/State"));
      assertEquals(0, frame.number("RealOutputs/SysId/RequestedVolts"));
      assertEquals("Idle", frame.output("Drive/Request"));
    }
  }

  public static void response(SimLog run, String option, double travelMeters) {
    run.checkMode("UTILITY", option);
    var active = run.active();
    var last = active.getLast();

    assertEquals(
        "COMPLETE",
        last.output("Response/Result"),
        last.summary("Response/Result", "Drive/Request"));
    assertEquals(1, active.stream().filter(f -> f.event("DriveResponse", "INITIALIZE")).count());
    int begin = SimLog.find(active, 0, "响应开始", f -> "RUNNING".equals(f.output("Response/Result")));
    int finish = SimLog.find(active, begin, "动作结束", f -> f.event("DriveResponse", "FINISH"));
    var frames = active.subList(begin, finish + 1);
    var start = frames.getFirst().pose("Simulation/GroundTruth");

    assertEquals(travelMeters, frames.getFirst().number("RealOutputs/Response/TargetMeters"));
    boolean steer = travelMeters == 0;
    double steady = 0;

    if (steer) {
      checkAngleSequence(frames);
    } else {
      steady = checkTravel(frames, start, Math.signum(travelMeters));
    }

    double min = Double.POSITIVE_INFINITY;
    double max = Double.NEGATIVE_INFINITY;
    double worstAge = 0;
    checkFeedbackRates(frames.getFirst());
    int firstMotor = 0;

    if (steer) {
      firstMotor = 4;
    }

    for (var f : frames) {
      assertTrue(f.flag("RealOutputs/RobotState/Pose/Precise"));
      var offset = f.pose("Simulation/GroundTruth").relativeTo(start);
      assertTrue(Math.abs(offset.getY()) <= .15);

      if (steer) {
        assertTrue(offset.getTranslation().getNorm() < .1);
      }

      long elapsed = f.data().getTimestampNanos() - frames.getFirst().data().getTimestampNanos();
      worstAge = Math.max(worstAge, checkMeasurements(f, elapsed));
      var currents = f.numbers("Drive/State/TorqueCurrentAmps");

      for (int i = firstMotor; i < firstMotor + 4; i++) {
        min = Math.min(min, currents[i]);
        max = Math.max(max, currents[i]);
      }
    }

    assertTrue(max > 0 && min < 0, "未观察到带符号电流");

    for (var f : active.subList(finish, active.size())) {
      assertEquals("Idle", f.output("Drive/Request"));
      assertEquals(0, f.number("RealOutputs/Response/SpeedMps"));
    }

    var end = last.pose("Simulation/GroundTruth").relativeTo(start);
    System.out.printf(
        "行程 %.4f m 横偏 %.4f m 稳速 %.2f s 电流 %.2f 至 %.2f A 最旧 %.1f ms 耗时 %.3f s%n",
        end.getX(),
        end.getY(),
        steady,
        min,
        max,
        worstAge * 1000,
        last.number("RealOutputs/Response/Elapsed"));
    assertEquals(travelMeters, end.getX(), .05);
    assertTrue(Math.abs(end.getY()) < .05 && last.modelSpeed() < .05);
    assertTrue(Math.abs(end.getRotation().getDegrees()) < 2);
  }

  private static void checkAngleSequence(List<Frame> frames) {
    double[] degrees = {0, 15, -15, 0, 60, 0, -60, 0};
    int i = 0;

    for (int step = 0; step < degrees.length; step++) {
      long settledSince = -1;

      while (i < frames.size() && frames.get(i).integer("RealOutputs/Response/Step") == step) {
        var f = frames.get(i++);
        assertEquals(degrees[step], f.number("RealOutputs/Response/Degrees"));

        // 切步拍仍发本步目标。最后的 FINISH 拍只读实测输入，输出已切到 Idle。
        if (i < frames.size()) {
          checkSteerTargets(f, degrees[step]);
        }

        if (!settled(f, degrees[step])) {
          settledSince = -1;
        } else if (settledSince < 0) {
          settledSince = f.data().getTimestampNanos();
        }
      }

      assertTrue(settledSince >= 0, "定角第 " + step + " 步缺失或结束时未到位");
      long held = frames.get(i - 1).data().getTimestampNanos() - settledSince;
      assertTrue(held >= 150_000_000L, "定角第 " + step + " 步仅连续到位 " + held + " ns");
    }

    assertEquals(frames.size(), i, "预期八步后仍有定角动作");
  }

  private static boolean settled(Frame f, double degrees) {
    var wheels =
        f.data()
            .get(
                "Drive/State/ModuleVelocities",
                SwerveModuleVelocity.struct,
                new SwerveModuleVelocity[0]);
    assertEquals(4, wheels.length);

    for (var wheel : wheels) {
      double error = Math.IEEEremainder(wheel.angle.getDegrees() - degrees, 180);

      if (!(Math.abs(error) <= 2 && Math.abs(wheel.velocity) < .1)) {
        return false;
      }
    }

    var velocity = f.velocity("RealOutputs/Simulation/TrueVelocity");
    return Math.hypot(velocity.vx, velocity.vy) <= .05 && Math.abs(velocity.omega) <= .08;
  }

  private static void checkSteerTargets(Frame f, double angle) {
    assertEquals("SteerResponse", f.output("Drive/Request"));
    var targets =
        f.data()
            .get(
                "RealOutputs/Drive/ModuleTargets",
                SwerveModuleVelocity.struct,
                new SwerveModuleVelocity[0]);
    assertEquals(4, targets.length);

    for (var target : targets) {
      assertEquals(0, target.velocity);
      assertEquals(angle, target.angle.getDegrees(), 1e-6);
    }

    for (String axis : List.of("X", "Y")) {
      assertArrayEquals(new double[4], f.numbers("RealOutputs/Drive/Force" + axis + "Newtons"));
    }
  }

  private static double checkTravel(List<Frame> frames, Pose2d start, double direction) {
    long steadySince = -1;
    long longest = 0;

    for (var f : frames) {
      double request = f.number("RealOutputs/Response/SpeedMps");
      assertTrue(Math.abs(request) <= 1 && request * direction >= 0);

      // 真值速度先转到场地，再投影到起步纵轴。反向滑动或横移不能计入稳速段。
      var truth = f.pose("Simulation/GroundTruth");
      var velocity =
          f.velocity("RealOutputs/Simulation/TrueVelocity").toFieldRelative(truth.getRotation());
      double speed = direction * velocity.toRobotRelative(start.getRotation()).vx;

      if (request == direction && speed >= .9 && speed <= 1.1) {
        long now = f.data().getTimestampNanos();

        if (steadySince < 0) {
          steadySince = now;
        }

        longest = Math.max(longest, now - steadySince);
      } else {
        steadySince = -1;
      }
    }

    assertTrue(longest > 200_000_000L, "同向满速最长连续 " + longest + " ns");
    return longest / 1e9;
  }

  private static void checkFeedbackRates(Frame first) {
    var rates = first.numbers("Drive/State/FeedbackFrequencyHz");
    assertEquals(32, rates.length);
    assertEquals(32, first.numbers("Drive/State/FeedbackTimestampSeconds").length);
    assertEquals(32, first.strings("Drive/State/FeedbackStatus").length);
    assertEquals(8, first.strings("Drive/State/ControlMode").length);

    for (int i = 0; i < rates.length; i++) {
      double expected = i % 4 == 3 ? 50 : 100;
      assertTrue(Double.isFinite(rates[i]) && rates[i] >= expected);
    }

    for (var key : List.of("TorqueCurrentAmps", "ClosedLoopReference", "ClosedLoopError")) {
      assertEquals(8, first.numbers("Drive/State/" + key).length);
    }
  }

  private static double checkMeasurements(Frame f, long elapsedNanos) {
    var modes = f.strings("Drive/State/ControlMode");
    var times = f.numbers("Drive/State/FeedbackTimestampSeconds");
    var status = f.strings("Drive/State/FeedbackStatus");

    for (var key : List.of("TorqueCurrentAmps", "ClosedLoopReference", "ClosedLoopError")) {
      var values = f.numbers("Drive/State/" + key);

      for (double value : values) {
        assertTrue(Double.isFinite(value));
      }
    }

    double worst = 0;

    for (int i = 0; i < 32; i++) {
      double age = f.time() - times[i];
      assertTrue(age >= -.02 && age <= .06);
      worst = Math.max(worst, age);
      assertEquals("OK", status[i]);
    }

    // 首次输出后只允许模式名称延迟到达，其他反馈从第一拍起逐路核对。
    if (elapsedNanos < 100_000_000L) {
      return worst;
    }

    for (int i = 0; i < 4; i++) {
      assertTrue(List.of("VelocityVoltage", "VelocityVoltageFOC").contains(modes[i]), modes[i]);
      assertTrue(
          List.of("PositionVoltage", "PositionVoltageFOC").contains(modes[i + 4]), modes[i + 4]);
    }

    return worst;
  }
}
