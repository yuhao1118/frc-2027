// 从追撞试验的同一段记录核对空中驱动、原始传感器和估计偏差。
// 物理与传感器链必须成立。定位能否及时恢复单独报告，不用控制结果代替实测。
package frc.robot.drive;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.subsystems.vision.VisionIOInputsAutoLogged;
import frc.robot.support.SimLog.Frame;
import java.util.Arrays;
import java.util.DoubleSummaryStatistics;
import java.util.List;

final class ImpactChecks {
  private static final String PHYSICS = "RealOutputs/Simulation/Physics/";
  private static final String ARENA = "RealOutputs/Simulation/Arena/";
  private static final String DRIVE = "Drive/State/";

  private ImpactChecks() {}

  static void verify(List<Frame> frames, RampStep takeoff, RampStep end, RampStep landing) {
    double collision = firstImpact(frames);
    assertTrue(collision < takeoff.time(), "腾空前没有追撞");

    // 用最近一次设备更新把物理秒映射为设备时钟。日志送达时间不能充当传感器采样时间。
    double start = deviceTime(takeoff);
    double stop = deviceTime(end);
    var rotors = new DoubleSummaryStatistics();
    var distance = new DoubleSummaryStatistics();
    var yaw = new DoubleSummaryStatistics();
    double volts = 0, torque = 0;

    for (var f : frames) {
      double now = f.number(PHYSICS + "Time");

      if (now >= takeoff.time() && now <= end.time()) {
        volts = Math.max(volts, mean(f.numbers(DRIVE + "DriveVolts"), 0));
        torque = Math.max(torque, mean(f.numbers(PHYSICS + "DriveTorqueNm"), 0));
      }

      var times = f.numbers(DRIVE + "SampleTimestamps");
      var angles = f.numbers(DRIVE + "SampleYawRadians");
      var turns = f.numbers(DRIVE + "SampleDriveRotorRotations");
      var meters = f.numbers(DRIVE + "SampleDistancesMeters");

      assertEquals(times.length, angles.length);
      assertEquals(4 * times.length, turns.length);
      assertEquals(4 * times.length, meters.length);

      for (int i = 0; i < times.length; i++) {
        if (times[i] < start || times[i] > stop) {
          continue;
        }

        rotors.accept(mean(turns, 4 * i));
        distance.accept(mean(meters, 4 * i));
        yaw.accept(Math.toDegrees(angles[i]));
      }
    }

    assertTrue(volts > 0 && torque > 0, "空中无电机输出");
    assertTrue(
        end.wheelAngle() > takeoff.wheelAngle() && end.wheelSpeed() > takeoff.wheelSpeed(),
        "空中轮轴没有加速");
    assertTrue(rotors.getCount() >= 2 && rotors.getMax() > rotors.getMin(), "空中缺少连续转子读数");
    assertTrue(distance.getMax() > distance.getMin() && Double.isFinite(yaw.getAverage()));
    System.out.printf(
        "追撞 %.4f s，最长飞行 %.4f–%.4f s，轮速 %.2f→%.2f rad/s，轮轴转过 %.3f rad，四轮均值峰值 %.2f V / %.2f Nm%n",
        collision,
        takeoff.time(),
        end.time(),
        takeoff.wheelSpeed(),
        end.wheelSpeed(),
        end.wheelAngle() - takeoff.wheelAngle(),
        volts,
        torque);
    System.out.printf(
        "空中 %d 个样本，驱动转子变化 %.2f 圈，编码距离范围 %.3f m，质心前进 %.3f m，陀螺仪 %.3f 至 %.3f°%n",
        rotors.getCount(),
        rotors.getMax() - rotors.getMin(),
        distance.getMax() - distance.getMin(),
        end.center().getX() - takeoff.center().getX(),
        yaw.getMin(),
        yaw.getMax());
    observations(frames, start, stop);
    positioning(frames, collision, landing.time());
  }

  private static double mean(double[] values, int offset) {
    return Arrays.stream(values, offset, offset + 4).average().orElseThrow();
  }

  private static double firstImpact(List<Frame> frames) {
    double first = Double.POSITIVE_INFINITY;
    double impulse = 0;

    for (var f : frames) {
      var pairs = f.strings(ARENA + "ContactPair");
      var forces = f.numbers(ARENA + "ContactImpulse");
      var times = f.numbers(ARENA + "ContactTime");

      for (int i = 0; i < pairs.length; i++) {
        if (forces[i] <= 0) {
          continue;
        }

        assertTrue(
            pairs[i].equals("ImpactCar/Robot") || pairs[i].equals("Robot/ImpactCar"),
            "撞到其他障碍 " + pairs[i]);
        first = Math.min(first, times[i]);
        impulse += forces[i];
      }
    }

    assertTrue(impulse > 0, "没有后车冲量");
    return first;
  }

  private static double deviceTime(RampStep step) {
    var f = step.frame();
    return f.number(PHYSICS + "DeviceTime") - (f.number(PHYSICS + "Time") - step.time());
  }

  private static void observations(List<Frame> frames, double start, double stop) {
    var latency = new DoubleSummaryStatistics();
    var arrival = new DoubleSummaryStatistics();

    for (var f : frames) {
      if (f.time() < start) {
        continue;
      }

      var raw = new VisionIOInputsAutoLogged();
      raw.fromLog(f.data().getSubtable("Vision/Frames"));

      for (var shot : raw.measurements) {
        if (shot.captureTime() < start || shot.captureTime() > stop) {
          continue;
        }

        assertTrue(shot.publishTime() >= shot.captureTime());
        latency.accept(1000 * (shot.publishTime() - shot.captureTime()));
        arrival.accept(1000 * (f.time() - shot.captureTime()));
      }
    }

    assertTrue(latency.getCount() > 0, "没有空中曝光的传感器记录");
    System.out.printf(
        "空中曝光 %d 帧，曝光到发布 %.1f–%.1f ms，到读取周期 %.1f–%.1f ms%n",
        latency.getCount(), latency.getMin(), latency.getMax(), arrival.getMin(), arrival.getMax());
  }

  private static void positioning(List<Frame> frames, double collision, double landing) {
    double translation = 0, angle = 0, permitted = 0, inside = -1, recovered = -1;
    double initial = 0;

    for (int i = 0; i < frames.size(); i++) {
      var f = frames.get(i);
      double t = f.number(PHYSICS + "Time");
      var delta = f.pose("RobotState/Pose/FusedPose").relativeTo(ArenaChecks.truth(f));
      double error = delta.getTranslation().getNorm();

      if (t < collision) {
        initial = error;
        continue;
      }

      translation = Math.max(translation, error);
      angle = Math.max(angle, Math.abs(delta.getRotation().getDegrees()));

      if (i + 1 < frames.size() && error > .10 && f.flag("RealOutputs/RobotState/Pose/Precise")) {
        permitted += frames.get(i + 1).time() - f.time();
      }

      if (t < landing || recovered >= 0) {
        continue;
      }

      if (error > .03) {
        inside = -1;
      } else if (inside < 0) {
        inside = t;
      } else if (t - inside >= .20) {
        recovered = inside - landing;
      }
    }

    System.out.printf(
        "碰前误差 %.3f m，碰后峰值 %.3f m / %.2f°，超过 10 cm 仍有许可 %.3f s，落地后稳定回到 3 cm 用时 %.3f s（−1 未恢复）%n",
        initial, translation, angle, permitted, recovered);
  }
}
