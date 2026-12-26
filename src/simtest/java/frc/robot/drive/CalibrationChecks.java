// 逐轮核对驱动模式、闭环反馈和采样时效。位移与停车只按独立物理真值判断。
// 中途禁用辨识时，核对动作次数、轴向、电压和停车事件。
package frc.robot.drive;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.support.SimLog;
import frc.robot.support.SimLog.Frame;
import java.util.ArrayList;
import java.util.List;
import org.wpilib.math.kinematics.SwerveModuleVelocity;

public final class CalibrationChecks {
  private CalibrationChecks() {}

  public static void cancelled(SimLog run, String option) {
    run.checkMode("UTILITY", option);
    assertEquals(
        1, run.active().stream().filter(f -> f.event("CharacterizeDrive", "INITIALIZE")).count());
    var last = run.active().getLast();
    assertEquals("quasistatic-forward", last.output("SysId/State"));
    assertEquals(option.contains("Steer"), last.flag("RealOutputs/SysId/Steer"));
    assertTrue(last.number("RealOutputs/SysId/RequestedVolts") > .1);
    assertEquals("CANCELLED", run.after().getLast().output("SysId/Result"));
    for (var frame : run.after()) {
      assertEquals("none", frame.output("SysId/State"));
      assertEquals(0, frame.number("RealOutputs/SysId/RequestedVolts"));
      assertEquals("Idle", frame.output("Drive/Request"));
    }
  }

  public static void response(SimLog run, String option) {
    run.checkMode("UTILITY", option);
    var active = run.active();
    var start = active.getFirst().pose("Simulation/GroundTruth");
    var last = active.getLast();
    assertEquals(
        "COMPLETE",
        last.output("Response/Result"),
        last.summary("Response/Result", "Drive/Request"));
    int finish = SimLog.find(active, 0, "动作结束", f -> f.event("DriveResponse", "FINISH"));
    assertEquals(1, active.stream().filter(f -> f.event("DriveResponse", "INITIALIZE")).count());
    boolean steer = option.equals("SteerResponse");
    double target = 2;
    if (option.equals("DriveResponseReverse")) target = -2;
    if (steer) target = 0;
    var angles = new ArrayList<Double>();
    double min = Double.POSITIVE_INFINITY;
    double max = Double.NEGATIVE_INFINITY;
    double worstAge = 0;
    double steady = 0;
    double steadySince = Double.NaN;
    for (var f : active.subList(0, finish)) {
      if (!"RUNNING".equals(f.output("Response/Result"))) continue;
      assertTrue(f.flag("RealOutputs/RobotState/Pose/Precise"));
      assertTrue(f.flag("Drive/State/SetupVerified"));
      assertFalse(f.flag("Drive/State/ControlFault"));
      var offset = f.pose("Simulation/GroundTruth").relativeTo(start);
      assertTrue(Math.abs(offset.getY()) <= .15);
      if (steer) {
        checkSteer(f, angles);
        assertTrue(offset.getTranslation().getNorm() < .1);
      } else {
        double request = f.number("RealOutputs/Response/SpeedMps");
        assertTrue(Math.abs(request) <= 1 && request * target >= 0);
        // 按日志时间取最长连续稳速段，不能把多次短暂穿过目标速度累加。
        if (f.modelSpeed() >= .9 && f.modelSpeed() <= 1.1 && Math.abs(request) == 1) {
          if (Double.isNaN(steadySince)) steadySince = f.time();
          steady = Math.max(steady, f.time() - steadySince);
        } else {
          steadySince = Double.NaN;
        }
      }
      if (f.number("RealOutputs/Response/Elapsed") < .1) continue;
      worstAge = Math.max(worstAge, checkMeasurements(f));
      var currents = f.numbers("Drive/State/TorqueCurrentAmps");
      int first = 0;
      if (steer) first = 4;
      for (int i = first; i < first + 4; i++) {
        min = Math.min(min, currents[i]);
        max = Math.max(max, currents[i]);
      }
    }
    if (steer) assertEquals(List.of(0., 15., -15., 0., 60., 0., -60., 0.), angles);
    else assertTrue(steady > .2, "没有有效稳速段");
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
    assertEquals(target, end.getX(), .05);
    assertTrue(Math.abs(end.getY()) < .05 && last.modelSpeed() < .05);
    assertTrue(Math.abs(end.getRotation().getDegrees()) < 2);
  }

  private static void checkSteer(Frame f, List<Double> angles) {
    double angle = f.number("RealOutputs/Response/Degrees");
    if (angles.isEmpty() || angles.getLast() != angle) angles.add(angle);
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
    for (String axis : List.of("X", "Y"))
      assertArrayEquals(new double[4], f.numbers("RealOutputs/Drive/Force" + axis + "Newtons"));
  }

  private static double checkMeasurements(Frame f) {
    var modes = f.strings("Drive/State/ControlMode");
    var rates = f.numbers("Drive/State/FeedbackFrequencyHz");
    var times = f.numbers("Drive/State/FeedbackTimestampSeconds");
    var status = f.strings("Drive/State/FeedbackStatus");
    for (var key : List.of("TorqueCurrentAmps", "ClosedLoopReference", "ClosedLoopError")) {
      var values = f.numbers("Drive/State/" + key);
      assertEquals(8, values.length);
      for (double value : values) assertTrue(Double.isFinite(value));
    }
    double worst = 0;
    for (int i = 0; i < 32; i++) {
      double age = f.time() - times[i];
      assertTrue(age >= -.02 && age <= .06);
      worst = Math.max(worst, age);
      assertEquals("OK", status[i]);
      if (i % 4 == 3) assertTrue(rates[i] >= 50);
      else assertTrue(rates[i] >= 100);
    }
    for (int i = 0; i < 4; i++) {
      assertTrue(modes[i].startsWith("VelocityVoltage"));
      assertTrue(modes[i + 4].startsWith("PositionVoltage"));
    }
    return worst;
  }
}
