// 对照静止与固定侧撞，核对车身横移、里程计误差、定位恢复和两车供电隔离。
// 碰撞必须来自两车实际接触，不允许搬动车身或重置里程计。
package frc.robot.drive;

import static frc.robot.drive.ArenaChecks.truth;
import static org.junit.jupiter.api.Assertions.*;

import combata.world.WorldOptions;
import frc.robot.subsystems.drive.DriveConfig;
import frc.robot.support.SimLog;
import frc.robot.support.SimLog.Frame;
import java.util.Arrays;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Translation2d;

final class SideImpactChecks {
  private static final String ARENA = "RealOutputs/Simulation/Arena/";
  private static final String KEY = "RealOutputs/Simulation/ImpactCar/";
  private static final String PHYSICS = "RealOutputs/Simulation/Physics/";

  private SideImpactChecks() {}

  static void verify(SimLog run, WorldOptions options) {
    boolean hit = options.condition().equals("side");
    double impulse = validate(run, hit);
    var first = run.active().getFirst();
    double change = 0, gap = 0, wheel = 0, load = 0, ourAmps = 0, ourVolts = 0, otherVolts = 0;
    double radius = first.number(PHYSICS + "Radius");
    var start = first.numbers(PHYSICS + "WheelAngle");

    for (var f : run.active()) {
      change = Math.max(change, Math.abs(truth(f).getY() - truth(first).getY()));

      // 纯里程计从原点积分，按各自初值对齐后比较横移。
      double odometry =
          f.pose("RobotState/Pose/OdometryOnly").getY()
              - first.pose("RobotState/Pose/OdometryOnly").getY();
      gap = Math.max(gap, Math.abs(truth(f).getY() - truth(first).getY() - odometry));
      var angles = f.numbers(PHYSICS + "WheelAngle");

      for (int i = 0; i < 4; i++) {
        wheel = Math.max(wheel, Math.abs(angles[i] - start[i]) * radius);
      }

      if (f.integer(ARENA + "ContactCount") != 0) {
        continue;
      }

      double other = 0;

      if (hit) {
        other = f.number(KEY + "Amps");
      }

      // 看同一时刻。电梯在刚启动时会复位，即使本车没有行走也有电流。
      if (other > load || ourVolts == 0) {
        load = other;
        ourAmps = f.number("RealOutputs/Simulation/Battery/TotalAmps");
        ourVolts = f.number("RealOutputs/Simulation/Battery/BusVolts");

        if (other > 0) {
          otherVolts = f.number(KEY + "Volts");
        }
      }
    }

    System.out.printf(
        "侧碰 %s，车身横移 %.4f m，轮程 %.4f m，最大横移里程差 %.4f m，碰前测试车峰值时本车 %.2f A / %.3f V，测试车 %.2f A / %.3f V%n",
        options.condition(), change, wheel, gap, ourAmps, ourVolts, load, otherVolts);

    if (!hit) {
      assertTrue(change < .01 && gap < .01);
      assertEquals(0, impulse);
    } else {
      assertTrue(impulse > 1 && change > .025 && gap > .02 && change > wheel);

      // BatteryChecks 逐帧复算本车 11 支路及积分，这里另验对方明显掉压时我方仍独立。
      assertTrue(load > 20 && ourAmps < 10 && ourVolts > otherVolts + .20, "未观察到独立供电");
      recovery(run);
    }
  }

  // 精定位许可是程序的判断。实际误差单独按车身真值计算，不用许可反推准确度。
  private static void recovery(SimLog run) {
    var frames = run.active();
    int hit = SimLog.find(frames, 0, "固定侧撞", f -> f.integer(ARENA + "ContactCount") > 0);

    assertTrue(hit > 0);
    var before = frames.get(hit - 1);
    assertTrue(before.flag("RealOutputs/RobotState/Pose/Precise"), "碰前没有精定位许可");
    double time = frames.get(hit).time();
    double worst = 0, wrong = 0;
    int within = hit;

    for (int i = hit; i < frames.size(); i++) {
      var f = frames.get(i);
      double error =
          truth(f)
              .getTranslation()
              .getDistance(f.pose("RobotState/Pose/FusedPose").getTranslation());
      worst = Math.max(worst, error);

      if (error > .03) {
        within = i + 1;
      }

      if (error > .10 && f.flag("RealOutputs/RobotState/Pose/Precise") && i + 1 < frames.size()) {
        wrong += frames.get(i + 1).time() - f.time();
      }
    }

    double recovery = -1;

    if (within < frames.size()) {
      recovery = frames.get(within).time() - time;
    }

    System.out.printf(
        "侧撞定位 首碰 %.5f s，碰后误差峰值 %.5f m，此后保持 3 cm 内 %.5f s，超 10 cm 仍许可 %.5f s，观察 %.5f s%n",
        time, worst, recovery, wrong, frames.getLast().time() - time);
  }

  static void sustained(SimLog run) {
    double impulse = validate(run, true);
    var frames = run.active();
    int hit =
        SimLog.find(
            frames,
            0,
            "两车首撞",
            frame -> {
              var names = frame.strings(ARENA + "ContactPair");
              var impulses = frame.numbers(ARENA + "ContactImpulse");

              for (int i = 0; i < names.length; i++) {
                if (names[i].contains("Robot")
                    && names[i].contains("ImpactCar")
                    && impulses[i] > 0) {
                  return true;
                }
              }

              return false;
            });
    double time = frames.get(hit).time() - frames.getFirst().time();
    System.out.printf("首次两车接触 %.3f s，累计法向冲量 %.3f N·s%n", time, impulse);
    assertTrue(time >= 1.5 && time < 4.5 && impulse > 0);
    assertTrue(
        frames.stream()
            .anyMatch(f -> f.number(KEY + "ElapsedSeconds") > 4.5 && f.modelSpeed() > .65));
  }

  private static double validate(SimLog run, boolean hit) {
    run.checkMode("TELEOPERATED", "Teleop");
    double impulse = 0;
    double previousTime = -1;
    var nominal = DriveConfig.combatA().drive();
    boolean checkedModel = false;
    double previousAh = 0;

    for (var frame : run.active()) {
      assertNull(frame.data().get("RealOutputs/Drive/PoseReset"), "碰撞不能移动真值或重置估计");
      var pairs = frame.strings(ARENA + "ContactPair");
      var impulses = frame.numbers(ARENA + "ContactImpulse");

      for (int i = 0; i < pairs.length; i++) {
        if (pairs[i].contains("Robot") && pairs[i].contains("ImpactCar")) {
          impulse += impulses[i];
        }
      }

      var bodies = frame.data().get(KEY + "Pose", Pose2d.struct, new Pose2d[0]);
      var bumper = frame.data().get(KEY + "Bumper", Translation2d.struct, new Translation2d[0]);

      if (!hit) {
        assertEquals(0, bumper.length);
        assertEquals(0, bodies.length);
        assertNull(frame.data().get(KEY + "Amps"));
        assertTrue(Arrays.stream(pairs).noneMatch(pair -> pair.contains("ImpactCar")));
        continue;
      }

      assertEquals(1, bodies.length);
      assertEquals(5, bumper.length);
      assertEquals(bumper[0], bumper[4]);

      if (!checkedModel) {
        checkedModel = true;
        assertEquals(nominal.massKg(), frame.number(KEY + "MassKg"), 1e-9);
        assertEquals(nominal.wheelRadiusMeters(), frame.number(KEY + "Radius"), 1e-9);
        assertEquals(nominal.friction(), frame.number(KEY + "Friction"), 1e-9);
      }

      double speed = frame.number(KEY + "Speed");

      if (frame.integer(ARENA + "ContactCount") == 0) {
        assertTrue(speed <= 3.002, "无接触时主动超速");
      }

      assertTrue(frame.number(KEY + "Volts") > 0);
      assertTrue(frame.number(KEY + "AmpHours") >= previousAh);
      previousAh = frame.number(KEY + "AmpHours");
      assertTrue(frame.number(KEY + "AccelerationRequest") <= 3.00001);
      assertTrue(
          Math.abs(frame.number(KEY + "TorqueNm")) * 4
              <= frame.number(KEY + "MassKg") * 3 * frame.number(KEY + "Radius") + 1e-7);
      assertTrue(frame.number(KEY + "Grip") >= 0 && frame.number(KEY + "Grip") <= 1.00001);
      double elapsed = frame.number(KEY + "ElapsedSeconds");

      if (elapsed < 0) {
        continue;
      }

      if (elapsed != previousTime) {
        if (previousTime >= 0) {
          assertEquals(.1, elapsed - previousTime, .00001);
        }

        previousTime = elapsed;
      }

      var request = point(frame, "Request");
      assertEquals(0, request.getX(), 1e-9);
      double expected = 0;

      if (elapsed >= 1.5 && elapsed < 2.6) {
        expected = 3;
      }

      assertEquals(expected, request.getY(), 1e-9);
    }

    if (hit) {
      assertTrue(previousTime >= 2.6 && previousAh > 0);

      // 主线程交付停用状态后，下一批子步就必须撤掉转矩。
      double disabled = run.after().getFirst().number(PHYSICS + "Time");

      for (var f : run.after()) {
        if (f.number(PHYSICS + "Time") > disabled + .025) {
          stopped(f);
        }
      }

      stopped(run.after().getLast());
    }

    return impulse;
  }

  private static void stopped(Frame frame) {
    assertEquals(-1, frame.number(KEY + "ElapsedSeconds"));
    assertEquals(0, frame.number(KEY + "TorqueNm"));
    assertEquals(0, point(frame, "Request").getNorm());
  }

  private static Translation2d point(Frame f, String key) {
    assertNotNull(f.data().get(KEY + key));
    return f.data().get(KEY + key, Translation2d.struct, Translation2d.ZERO);
  }
}
