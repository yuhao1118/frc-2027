// 从同一次行驶区分几何偏差、沿程快慢、定位偏差、速度预算和保护代价。
// 限速看实际目标，仅在速度请求有效时读取。冲刺时序用物理子步计算。
package frc.robot.course;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.sim.WorldOptions;
import frc.robot.subsystems.drive.DriveConfig;
import frc.robot.support.SimLog;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import org.frcsim.course.Course;
import org.frcsim.course.Frame;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveModuleVelocity;

final class CourseMetrics {
  private static final String[] WHEELS = {"FL", "FR", "BL", "BR"};

  private CourseMetrics() {}

  static void report(SimLog run, WorldOptions options, CourseTrace trace) {
    var first = run.active().getFirst();
    var reference = new Tracking(options.course(), first.output("Auto/TrajectoryName"));
    var cross = new ArrayList<Double>();
    var delay = new ArrayList<Double>();
    var estimation = new ArrayList<Double>();
    var target = new ArrayList<Double>();
    var model = DriveConfig.combatA().drive();
    double volts = Double.POSITIVE_INFINITY;
    double limited = 0, requested = 0, executable = 0, actual = 0, spin = 0;
    double phase = 0;
    String traction = "无", wheelSpeed = "无";
    var active = run.active();
    for (int i = 0; i < active.size(); i++) {
      var f = active.get(i);
      double nextPhase = f.number("RealOutputs/Auto/Phase");
      assertTrue(nextPhase >= phase, "跟随参考时间倒退");
      phase = nextPhase;
      volts = Math.min(volts, f.number("RealOutputs/RobotState/Power/VoltageVolts"));
      if (i > 0 && !active.get(i - 1).output("RobotState/Power/Profile").equals("NORMAL"))
        limited += f.time() - active.get(i - 1).time();
      if (!f.output("Drive/Request").equals("Velocity")) continue;
      var pose = f.pose("Simulation/GroundTruth");
      var fused = f.pose("RobotState/Pose/FusedPose");
      var error = reference.error(pose, f.time() - first.time(), trace.progress()[i]);
      cross.add(error.cross());
      delay.add(error.delay());
      estimation.add(pose.getTranslation().getDistance(fused.getTranslation()));
      target.add(error.timed());
      requested = Math.max(requested, speed(f.velocity("RealOutputs/Drive/RequestedVelocity")));
      executable = Math.max(executable, speed(f.velocity("RealOutputs/Drive/ExecutableVelocity")));
      actual = Math.max(actual, f.modelSpeed());
      double[] use = f.numbers("RealOutputs/Simulation/Physics/GripUsage");
      double[] slip = f.numbers("RealOutputs/Simulation/Physics/Slip");
      var states =
          f.data()
              .get(
                  "RealOutputs/Drive/ModuleTargets",
                  SwerveModuleVelocity.struct,
                  new SwerveModuleVelocity[0]);
      assertEquals(4, states.length);
      for (int j = 0; j < 4; j++) {
        spin = Math.max(spin, Math.abs(slip[j]));
        if (use[j] >= .999 && traction.equals("无")) traction = WHEELS[j];
        if (Math.abs(states[j].velocity) >= model.maxModuleVelocity() * .999
            && wheelSpeed.equals("无")) wheelSpeed = WHEELS[j];
      }
    }
    assertTrue(Double.isFinite(volts + requested + executable + actual + spin));
    System.out.printf(
        "赛道 %s %s %s %d，P95 横偏 %.5f m、估计 %.5f m、同时刻参考 %.5f m、进度落后 %+.4f s，最低 %.3f V，非正常档 %.3f s%n",
        options.course().id(),
        options.pace(),
        options.condition(),
        options.seed(),
        p95(cross),
        p95(estimation),
        p95(target),
        p95(delay),
        volts,
        limited);
    System.out.printf(
        "峰速 规划 %.4f 请求 %.4f 可执行 %.4f 真值 %.4f m/s，峰值滑速 %.3f m/s，先触抓地上限 %s，先触轮速上限 %s%n",
        reference.peak(), requested, executable, actual, spin, traction, wheelSpeed);
    if (options.course() == Course.SPRINT) sprint(trace, model.maxVelocity());
  }

  private static double speed(ChassisVelocities v) {
    return Math.hypot(v.vx, v.vy);
  }

  private static double p95(List<Double> values) {
    assertFalse(values.isEmpty());
    Collections.sort(values);
    return values.get((int) Math.ceil(.95 * values.size()) - 1);
  }

  private static void sprint(CourseTrace trace, double limit) {
    var samples = trace.samples();
    double start = samples.getFirst().time();
    double forward = 0, reverse = 0, overThree = -1, longest = 0, maximumX = 0;
    double enter = Double.NaN, decelerationX = Double.NaN, peakAt = 0, forwardAt = 0, change = -1;
    Frame peak = samples.getFirst();
    for (var p : samples) {
      if (p.vx() > forward) {
        peak = p;
        forward = p.vx();
        peakAt = p.time() - start;
      }
      if (p.vx() > .20) forwardAt = p.time();
      if (p.vx() < -.20 && change < 0) change = p.time() - forwardAt;
      reverse = Math.min(reverse, p.vx());
      maximumX = Math.max(maximumX, p.x());
      if (p.vx() > 3 && overThree < 0) overThree = p.time() - start;
      if (Math.abs(p.vx()) >= .95 * limit) {
        if (Double.isNaN(enter)) enter = p.time();
        longest = Math.max(longest, p.time() - enter);
      } else enter = Double.NaN;
    }
    // 末次高于出程峰速 95% 的位置到最远点，排除中途小幅波动。
    for (var p : samples)
      if (p.time() >= peak.time() && p.vx() >= forward * .95) decelerationX = p.x();
    System.out.printf(
        "折返 前 %.4f 后 %.4f m/s，达峰 %.4f s，首超 3 m/s %.4f s，连续 95%% %.4f s，制动段 %.4f m，Q 偏移 %+.4f m，换向 %.4f s（负时长表示未达到）%n",
        forward,
        reverse,
        peakAt,
        overThree,
        longest,
        maximumX - decelerationX,
        maximumX - Course.Point.Q.x,
        change);
  }
}
