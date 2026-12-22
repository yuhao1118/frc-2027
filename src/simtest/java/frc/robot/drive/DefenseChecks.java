// 按同一趟整车日志验证对手的延迟、独立电源、动力上限和接触，再比较相同输入的通过情况。
// 只核对实际发生的结果。某种防守是否更好由人根据画面、时间和路线决定。
package frc.robot.drive;

import static frc.robot.drive.ArenaChecks.truth;
import static org.junit.jupiter.api.Assertions.*;

import frc.robot.sim.WorldOptions;
import frc.robot.sim.WorldOptions.Exercise;
import frc.robot.sim.WorldOptions.Opponent;
import frc.robot.subsystems.drive.DriveConfig;
import frc.robot.support.SimLog;
import frc.robot.support.SimLog.Frame;
import java.util.Arrays;
import java.util.LinkedHashSet;
import java.util.Set;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Translation2d;

public final class DefenseChecks {
  private static final String ARENA = "RealOutputs/Simulation/Arena/";
  private static final String KEY = "RealOutputs/Simulation/Defender/";
  private static final String PHYSICS = "RealOutputs/Simulation/Physics/";

  private DefenseChecks() {}

  static void side(SimLog run, WorldOptions options) {
    var stats = validate(run, options);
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
      for (int i = 0; i < 4; i++) wheel = Math.max(wheel, Math.abs(angles[i] - start[i]) * radius);
      if (f.integer(ARENA + "ContactCount") != 0) continue;
      double other = 0;
      if (options.opponent() == Opponent.FIXED) other = f.number(KEY + "Amps");
      // 看同一时刻。电梯在刚启动时会复位，即使本车没有行走也有电流。
      if (other > load || ourVolts == 0) {
        load = other;
        ourAmps = f.number("RealOutputs/Simulation/Battery/TotalAmps");
        ourVolts = f.number("RealOutputs/Simulation/Battery/BusVolts");
        if (other > 0) otherVolts = f.number(KEY + "Volts");
      }
    }
    System.out.printf(
        "侧碰 %s，车身横移 %.4f m，轮程 %.4f m，最大横移里程差 %.4f m，碰前对手峰值时本车 %.2f A / %.3f V，对手 %.2f A / %.3f V%n",
        options.condition(), change, wheel, gap, ourAmps, ourVolts, load, otherVolts);
    if (options.opponent() == Opponent.OFF) {
      assertTrue(change < .01 && gap < .01);
      assertEquals(0, stats.impulse);
    } else {
      assertTrue(stats.impulse > 1 && change > .025 && gap > .02 && change > wheel);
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
      if (error > .03) within = i + 1;
      if (error > .10 && f.flag("RealOutputs/RobotState/Pose/Precise") && i + 1 < frames.size())
        wrong += frames.get(i + 1).time() - f.time();
    }
    double recovery = -1;
    if (within < frames.size()) recovery = frames.get(within).time() - time;
    System.out.printf(
        "侧撞定位 首碰 %.5f s，碰后误差峰值 %.5f m，此后保持 3 cm 内 %.5f s，超 10 cm 仍许可 %.5f s，观察 %.5f s%n",
        time, worst, recovery, wrong, frames.getLast().time() - time);
  }

  public static void defense(SimLog run) {
    var options = WorldOptions.read(Exercise.DEFENSE);
    var stats = validate(run, options);
    var last = run.active().getLast();
    System.out.printf(
        "策略 %s %s %s，路线 %s / %s / %s，状态 %s，终点 (%.3f, %.3f)，最大 x %.3f m%n",
        options.world(),
        options.opponent(),
        options.condition(),
        last.output("Simulation/Drill/IslandSide"),
        last.output("Simulation/Drill/Lane"),
        last.output("Simulation/Drill/PostSide"),
        last.output("Simulation/Drill/Status"),
        truth(last).getX(),
        truth(last).getY(),
        run.active().stream().mapToDouble(f -> truth(f).getX()).max().orElseThrow());
    if (!options.world().equals("practice") || !options.condition().equals("nominal")) {
      assertTrue(stats.travel > .15);
      assertTrue(stats.actions.contains("GUARD"));
      feint(run, options);
      return;
    }
    assertEquals("SOUTH", last.output("Simulation/Drill/IslandSide"));
    if (options.opponent() == Opponent.OFF) {
      assertEquals("MIDDLE", last.output("Simulation/Drill/Lane"));
      assertTrue(truth(last).getX() > 12, "无防守时车尾应当通过门线");
      assertEquals(0, last.integer(ARENA + "ContactCount"));
      assertEquals(0, stats.impulse);
    } else {
      assertTrue(stats.impulse > 1 && stats.travel > .15, "防守车没有实际拦截");
      if (options.opponent() == Opponent.PRESS) pressure(run);
    }
  }

  private static void feint(SimLog run, WorldOptions options) {
    int sign = 1;
    if (options.condition().equals("south")) sign = -1;
    var start = run.active().getFirst();
    var home = start.data().get(ARENA + "DefenderPose", Pose2d.struct, new Pose2d[0])[0];
    double steer = -1, reaction = -1, shift = 0;
    for (var frame : run.active()) {
      if (steer < 0 && sign * frame.number("Driver/Left") > .40)
        steer = frame.number(PHYSICS + "Time");
      if (!frame.output("Simulation/Defender/Action").equals("GUARD")) continue;
      var target = point(frame, "Target");
      double dy = (target.getY() - home.getY()) * sign;
      if (dy > .025 && reaction < 0) {
        assertTrue(steer >= 0, "假动作之前已经预判");
        assertTrue(frame.number(KEY + "ObservedAt") >= steer - 1e-6);
        reaction = frame.number(KEY + "DecisionTime");
      }
      shift = Math.max(shift, dy);
    }
    System.out.printf(
        "反应 %s %s，试探 %.4f s，第一次变向目标 %.4f s，间隔 %.4f s，最大目标移动 %+.4f m%n",
        options.world(), options.condition(), steer, reaction, reaction - steer, shift * sign);
    assertTrue(reaction - steer >= .15 - 1e-6 && reaction - steer < .45);
    assertTrue(shift > .25);
  }

  private static void verifySight(SimLog run, double timestamp, Translation2d position) {
    // 控制周期只留最后一个真值，按最近实际物理时刻和最大行驶速度核对历史样本。
    Frame closest = run.active().getFirst();
    double distance = Double.POSITIVE_INFINITY;
    for (var frame : run.active()) {
      double gap = Math.abs(frame.number(PHYSICS + "Time") - timestamp);
      if (gap > distance) break;
      closest = frame;
      distance = gap;
    }
    assertTrue(
        truth(closest).getTranslation().getDistance(position) <= 6 * distance + .002,
        "对手看到的位置与过去的真值不符");
  }

  private static void pressure(SimLog run) {
    double release = -1;
    double pursue = -1;
    boolean clear = false;
    for (var f : run.active()) {
      var action = f.output("Simulation/Defender/Action");
      if (action.equals("RETREAT") && release < 0) {
        release = f.number(KEY + "DecisionTime");
        assertTrue(f.number(KEY + "PressSeconds") >= 1.5, "未持续贴压就退让");
      }
      if (release >= 0) {
        if (f.number(KEY + "PressSeconds") == 0) clear = true;
        if (action.equals("PRESS") && pursue < 0) {
          pursue = f.number(KEY + "DecisionTime");
          assertTrue(clear, "没有脱离就重新接近");
        }
      }
    }
    System.out.printf("退让 %.4f s，再拦截 %.4f s，间隔 %.4f s%n", release, pursue, pursue - release);
    assertTrue(release >= 0 && pursue - release >= .5, "没有可见的退让和再次拦截");
  }

  private static final class Stats {
    final Set<String> actions = new LinkedHashSet<>();
    double impulse;
    double travel;
    double peakSpeed;
    double peakAmps;
    double press;
    double contact;
    double lastDecision = -1;
    int decisions;
  }

  private static Stats validate(SimLog run, WorldOptions options) {
    run.checkMode("TELEOPERATED", "Teleop");
    var stats = new Stats();
    var nominal = DriveConfig.combatA().drive();
    Pose2d start = null;
    double previousAh = 0;
    for (var frame : run.active()) {
      assertNull(frame.data().get("RealOutputs/Drive/PoseReset"), "碰撞不能移动真值或重置估计");
      var pairs = frame.strings(ARENA + "ContactPair");
      var impulses = frame.numbers(ARENA + "ContactImpulse");
      for (int i = 0; i < pairs.length; i++)
        if (pairs[i].contains("Robot") && pairs[i].contains("Defender"))
          stats.impulse += impulses[i];
      var bodies = frame.data().get(ARENA + "DefenderPose", Pose2d.struct, new Pose2d[0]);
      var bumper =
          frame.data().get(ARENA + "DefenderBumper", Translation2d.struct, new Translation2d[0]);
      if (options.opponent() == Opponent.OFF) {
        assertEquals(0, bumper.length);
        assertEquals(0, bodies.length);
        assertNull(frame.data().get(KEY + "Amps"));
        assertTrue(Arrays.stream(pairs).noneMatch(pair -> pair.contains("Defender")));
        continue;
      }
      assertEquals(1, bodies.length);
      assertEquals(5, bumper.length);
      assertEquals(bumper[0], bumper[4]);
      var body = bodies[0];
      if (start == null) {
        start = body;
        assertEquals(nominal.massKg(), frame.number(KEY + "MassKg"), 1e-9);
        assertEquals(nominal.wheelRadiusMeters(), frame.number(KEY + "Radius"), 1e-9);
        assertEquals(nominal.friction(), frame.number(KEY + "Friction"), 1e-9);
      }
      stats.travel =
          Math.max(stats.travel, body.getTranslation().getDistance(start.getTranslation()));
      double speed = frame.number(KEY + "Speed");
      if (frame.integer(ARENA + "ContactCount") == 0) assertTrue(speed <= 3.002, "无接触时主动超速");
      stats.peakSpeed = Math.max(stats.peakSpeed, speed);
      stats.peakAmps = Math.max(stats.peakAmps, frame.number(KEY + "Amps"));
      stats.contact = Math.max(stats.contact, frame.number(KEY + "TouchSeconds"));
      stats.press = Math.max(stats.press, frame.number(KEY + "PressSeconds"));
      assertTrue(frame.number(KEY + "Volts") > 0);
      assertTrue(frame.number(KEY + "AmpHours") >= previousAh);
      previousAh = frame.number(KEY + "AmpHours");
      assertTrue(point(frame, "Request").getNorm() <= 3.00001);
      assertTrue(frame.number(KEY + "AccelerationRequest") <= 3.00001);
      assertTrue(
          Math.abs(frame.number(KEY + "TorqueNm")) * 4
              <= frame.number(KEY + "MassKg") * 3 * frame.number(KEY + "Radius") + 1e-7);
      assertTrue(frame.number(KEY + "Grip") >= 0 && frame.number(KEY + "Grip") <= 1.00001);
      var action = frame.output("Simulation/Defender/Action");
      if (action.equals("DISABLED")) continue;
      stats.actions.add(action);
      double now = frame.number(KEY + "DecisionTime");
      double observed = frame.number(KEY + "ObservedAt");
      if (now != stats.lastDecision) {
        if (stats.lastDecision >= 0) assertEquals(.1, now - stats.lastDecision, .00001, "决策间隔");
        stats.lastDecision = now;
        stats.decisions++;
        if (action.equals("WAIT") || options.opponent() == Opponent.FIXED)
          assertEquals(-1, observed);
        else {
          assertTrue(now - observed >= .15 - 1e-8 && now - observed < .153);
          var p = frame.data().get(KEY + "Observed", Translation2d.struct, new Translation2d[0]);
          var v =
              frame
                  .data()
                  .get(KEY + "ObservedVelocity", Translation2d.struct, new Translation2d[0]);
          assertEquals(1, p.length);
          assertEquals(1, v.length);
          assertEquals(p[0].plus(v[0].times(.4)), point(frame, "Forecast"));
          verifySight(run, observed, p[0]);
          if (options.world().equals("practice")) {
            var target = point(frame, "Target");
            if (action.equals("GUARD")) {
              assertEquals(10, target.getX(), 1e-8);
              assertTrue(target.getY() >= 2.5 && target.getY() <= 5.5);
            } else if (!action.equals("STUCK")) {
              assertTrue(target.getX() >= 9.4 && target.getX() <= 15);
              assertTrue(target.getY() >= 2.6 && target.getY() <= 7.2);
            }
          }
        }
      }
    }
    System.out.printf(
        "双车 %s，决策 %d，%s，最大位移 %.3f m，最高速 %.3f m/s，接触 %.4f s，最长贴压 %.4f s，累计法向冲量 %.2f N·s，对车峰值 %.2f A%n",
        options.opponent(),
        stats.decisions,
        stats.actions,
        stats.travel,
        stats.peakSpeed,
        stats.contact,
        stats.press,
        stats.impulse,
        stats.peakAmps);
    if (options.opponent() != Opponent.OFF) {
      assertTrue(stats.decisions > 5 && previousAh > 0);
      // 主线程交付禁用状态后的下一批子步必须撤掉转矩，不能只在最后一帧停车。
      double disabled = run.after().getFirst().number(PHYSICS + "Time");
      for (var f : run.after())
        if (f.number(PHYSICS + "Time") > disabled + .025) {
          assertEquals("DISABLED", f.output("Simulation/Defender/Action"));
          assertEquals(0, f.number(KEY + "TorqueNm"));
        }
      var last = run.after().getLast();
      assertEquals("DISABLED", last.output("Simulation/Defender/Action"));
      assertEquals(0, last.number(KEY + "TorqueNm"));
      assertEquals(0, point(last, "Request").getNorm());
    }
    return stats;
  }

  private static Translation2d point(Frame f, String key) {
    assertNotNull(f.data().get(KEY + key));
    return f.data().get(KEY + key, Translation2d.struct, Translation2d.ZERO);
  }
}
