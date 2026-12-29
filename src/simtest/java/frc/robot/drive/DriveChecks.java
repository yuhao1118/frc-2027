// 用手柄输入、实际运动和调度事件检查接管、重按与断连。
// 每次禁用后底盘也应回到 Idle，这项单独用于所有整车场景。
package frc.robot.drive;

import static frc.robot.support.SimLog.find;
import static org.junit.jupiter.api.Assertions.*;

import frc.robot.RobotVariant;
import frc.robot.support.SimLog;
import frc.robot.support.SimLog.Frame;
import java.util.Arrays;
import java.util.List;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.util.MathUtil;

public final class DriveChecks {
  public static void endurance(SimLog run) {
    timing(run);
    long driving = run.active().stream().filter(f -> f.modelSpeed() > 1).count();
    System.out.printf("超过 1 m/s 的行驶样本 %d%n", driving);
    assertTrue(driving > 4000, "行驶样本不足");
  }

  public static void impact(SimLog run) {
    timing(run);
    SideImpactChecks.sustained(run);
  }

  private static void timing(SimLog run) {
    run.checkMode("TELEOPERATED", "Teleop");
    var frames = run.active();
    assertTrue(frames.getLast().time() - frames.getFirst().time() >= 60);

    if (frames.getFirst().output("Simulation/Run/Vehicle").equals(RobotVariant.SUBZERO.id())) {
      // 两项 SubZero 耐久场景都长按一次 Back 换侧，不能同时启动底盘寻路。
      assertTrue(
          frames.stream().anyMatch(f -> f.output("Superstructure/State").equals("SIDE_CHANGE")));
      assertTrue(frames.stream().noneMatch(f -> f.event("PathfindToPose", "INITIALIZE")));
      assertTrue(
          frames.stream()
              .anyMatch(
                  f ->
                      f.output("Superstructure/State").equals("ALGAE_IDLE")
                          && f.flag("RealOutputs/Superstructure/Ready")));
      assertTrue(
          frames.stream()
              .anyMatch(f -> f.number("RealOutputs/Simulation/Mechanisms/CarriageMeters") > .87));
      assertTrue(
          frames.stream().allMatch(f -> f.output("Superstructure/FaultReason").equals("NONE")));
      assertTrue(frames.stream().anyMatch(f -> f.strings("Vision/Frames/Cameras").length == 4));
    }

    for (String key : new String[] {"SolveMs", "NativeMs", "BatchMs"}) {
      double[] values =
          frames.stream()
              .flatMapToDouble(
                  f -> Arrays.stream(f.numbers("RealOutputs/Simulation/Physics/" + key)))
              .sorted()
              .toArray();
      assertTrue(values.length > 10000, "设备回调不足");
      double p95 = values[(int) Math.ceil(values.length * .95) - 1];
      System.out.printf(
          "%s 共 %d 批，P95 %.3f ms，P99 %.3f ms，超 5 ms 共 %d 批，最大 %.3f ms%n",
          key,
          values.length,
          p95,
          values[(int) Math.ceil(values.length * .99) - 1],
          Arrays.stream(values).filter(cost -> cost > 5).count(),
          values[values.length - 1]);
      assertTrue(p95 < 5, key + " 超过设备回调周期");
    }

    var ages =
        frames.stream()
            .mapToDouble(f -> 1000 * f.number("RealOutputs/Simulation/Physics/AgeSeconds"))
            .sorted()
            .toArray();
    System.out.printf(
        "设备年龄 P95 %.3f ms，P99 %.3f ms，最大 %.3f ms%n",
        ages[(int) Math.ceil(ages.length * .95) - 1],
        ages[(int) Math.ceil(ages.length * .99) - 1],
        ages[ages.length - 1]);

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
      assertTrue(request.vx > .5);
      assertEquals(0, request.vy, 1e-6);
    }

    assertTrue(to.getX() - from.getX() > .45, "场地前向位移不足 " + from + " -> " + to);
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

  /** 复用坡道的逐毫秒抓地与间隙校验。只认连续离地，不能把一帧失载解释成倾覆。 */
  public static void load(List<Frame> frames, int home, int high, int stopped) {
    String key = "RealOutputs/Simulation/Physics/";
    var steps = RampStep.read(frames);
    var low =
        frames.get(home).data().get(key + "MassCenter", Translation3d.struct, Translation3d.ZERO);
    var top =
        frames.get(high).data().get(key + "MassCenter", Translation3d.struct, Translation3d.ZERO);
    assertTrue(top.getZ() > low.getZ() + .1);
    double pitch = 0, roll = 0;
    for (var step : steps) {
      pitch = Math.max(pitch, Math.abs(step.pitch()));
      roll = Math.max(roll, Math.abs(step.roll()));
    }
    double maxFront = 0,
        minRear = Double.POSITIVE_INFINITY,
        peakSpeed = 0,
        headingError = 0,
        maxGap = 0;
    String peakState = "无";
    double peakAt = 0;
    int[] consecutive = new int[4], longest = new int[4];
    int samples = 0;
    for (int i = 0; i < frames.size(); i++) {
      var f = frames.get(i);
      var gap = f.numbers(key + "StepGap");
      var impulse = f.numbers(key + "StepNormalImpulse");
      for (int j = 0; j < gap.length; j++) {
        int wheel = j % 4;
        if (gap[j] > .0001 && impulse[j] < 1e-7) {
          longest[wheel] = Math.max(longest[wheel], ++consecutive[wheel]);
          if (gap[j] > maxGap) {
            maxGap = gap[j];
            peakAt = f.time();
            peakState = f.output("Superstructure/State");
          }
        } else {
          consecutive[wheel] = 0;
        }
      }

      if (i < high || i > stopped) {
        continue;
      }

      assertTrue(f.number("RealOutputs/Simulation/Mechanisms/CarriageMeters") > 1.32);
      peakSpeed = Math.max(peakSpeed, f.modelSpeed());
      var loads = f.numbers(key + "NormalNewtons");
      maxFront = Math.max(maxFront, loads[0] + loads[1]);
      minRear = Math.min(minRear, loads[2] + loads[3]);
      for (double yaw : f.numbers("Drive/State/SampleYawRadians")) {
        samples++;
        headingError =
            Math.max(
                headingError,
                Math.abs(
                    MathUtil.angleModulus(yaw - ArenaChecks.truth(f).getRotation().getRadians())));
      }
    }
    assertTrue(samples > 0 && maxFront > 63.5 * 9.81 / 2 && minRear < 63.5 * 9.81 / 2);
    System.out.printf(
        "回零 / L4 质心高 %.5f / %.5f m，高位峰速 %.3f m/s，前轴峰值 %.2f N，后轴最小 %.2f N，航向样本 %d，最大偏差 %.3f 度%n",
        low.getZ(),
        top.getZ(),
        peakSpeed,
        maxFront,
        minRear,
        samples,
        Math.toDegrees(headingError));
    System.out.printf(
        "全程 %d 步，最大横滚 %.3f 度，俯仰 %.3f 度，无载且间隙超过 0.1 mm 最长连续步数 %s，最大间隙 %.3f mm，所在帧 %.3f s %s%n",
        steps.size(), roll, pitch, Arrays.toString(longest), maxGap * 1000, peakAt, peakState);
    for (double load : frames.get(stopped).numbers(key + "NormalNewtons")) {
      assertTrue(load > 0, "制动结束后应恢复四轮支撑");
    }
  }
}
