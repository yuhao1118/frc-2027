// 用同一个物理世界驱动陪练车。控制只见自己的状态和至少 150 ms 前的对车位置、速度。
// 固定侧撞不读对车位置。每个子步按上个时刻作决定，碰撞发生后只更新接触记录。
package frc.robot.sim;

import frc.robot.sim.WorldOptions.Opponent;
import java.util.ArrayDeque;
import java.util.List;
import org.frcsim.Arena;
import org.frcsim.Arena.Contact;
import org.frcsim.Arena.Phase;
import org.frcsim.Arena.Pose;
import org.frcsim.Arena.Velocity;
import org.frcsim.Battery;
import org.frcsim.ChassisSpec;
import org.frcsim.DefenderDrive;
import org.frcsim.SwerveChassis;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;

final class Defender {
  private static final double DECISION_SECONDS = .1;
  private static final double SIGHT_DELAY = .15;
  private static final double FORECAST_SECONDS = .4;

  enum Action {
    DISABLED,
    WAIT,
    CROSS,
    BRAKE,
    HOME,
    GUARD,
    PRESS,
    RETREAT,
    STUCK
  }

  record Observation(double time, Translation2d position, Translation2d velocity) {}

  record Order(
      double time, Action action, Observation seen, Translation2d forecast, Translation2d target) {}

  record Frame(
      Pose2d pose,
      Velocity velocity,
      Order order,
      DefenderDrive.Output drive,
      double grip,
      double touchSeconds,
      double pressSeconds) {}

  private final SwerveChassis body;
  private final ChassisSpec chassis;
  private final DefenderDrive drive;
  private final Opponent mode;
  private final DefenseZone zone;
  private final ArrayDeque<Observation> history = new ArrayDeque<>();
  private Order order;
  private DefenderDrive.Output output;
  private double started = -1;
  private double nextDecision;
  private double lastTouch = -1;
  private double contactStart = -1;
  private double touchSeconds;
  private double retreatUntil = -1;
  private boolean stuck;

  static Pose2d start(WorldOptions options) {
    if (options.opponent() == Opponent.FIXED)
      return new Pose2d(6.2, 1.6, Rotation2d.fromDegrees(90));
    return new Pose2d(DefenseZone.forWorld(options.world()).home(), Rotation2d.fromDegrees(180));
  }

  Defender(Arena arena, ChassisSpec spec, WorldOptions options) {
    chassis = spec;
    mode = options.opponent();
    zone = DefenseZone.forWorld(options.world());
    var start = start(options);
    body =
        arena.car(
            "Defender",
            spec,
            new Pose(start.getX(), start.getY(), start.getRotation().getRadians()));
    drive = new DefenderDrive(body, spec, Battery.Spec.agm(.015));
  }

  ChassisSpec chassis() {
    return chassis;
  }

  void apply(double time, boolean enabled, SwerveChassis robot) {
    if (!enabled) {
      if (started >= 0 || order == null) {
        history.clear();
        started = -1;
        contactStart = -1;
        lastTouch = -1;
        retreatUntil = -1;
        stuck = false;
        order = new Order(time, Action.DISABLED, null, zone.home(), zone.home());
      }
      output = drive.drive(ArenaModel.STEP, false, 0, 0);
      return;
    }
    if (started < 0) {
      started = time;
      nextDecision = time;
      touchSeconds = 0;
    }
    if (mode != Opponent.FIXED) observe(time, robot.state());
    var p = body.state().pose();
    var self = new Translation2d(p.x(), p.y());
    if (time + 1e-9 >= nextDecision) {
      order = decide(time, self);
      nextDecision += DECISION_SECONDS;
    }
    var request =
        switch (order.action()) {
          case CROSS -> new Translation2d(0, 3);
          case DISABLED, BRAKE, WAIT, STUCK -> Translation2d.ZERO;
          default -> order.target().minus(self).times(2);
        };
    output = drive.drive(ArenaModel.STEP, true, request.getX(), request.getY());
  }

  private void observe(double time, SwerveChassis.State state) {
    var p = state.pose();
    var v = state.fieldVelocity();
    history.addLast(
        new Observation(time, new Translation2d(p.x(), p.y()), new Translation2d(v.vx(), v.vy())));
    // 队首始终保留最后一个已经足够老的样本。
    while (history.getFirst().time() + SIGHT_DELAY + ArenaModel.STEP <= time + 1e-9)
      history.removeFirst();
  }

  private Order decide(double time, Translation2d self) {
    if (mode == Opponent.FIXED) {
      // 避开本车启动后电梯复位的电流峰，单独观察来车加速对两块电池的影响。
      double elapsed = time - started;
      Action action = Action.WAIT;
      if (elapsed >= 1.5 - 1e-9) action = Action.CROSS;
      if (elapsed >= 2.6 - 1e-9) action = Action.BRAKE;
      return new Order(time, action, null, self, self);
    }
    Observation seen = history.getFirst();
    if (time - seen.time() < SIGHT_DELAY - 1e-9)
      return new Order(time, Action.WAIT, null, self, self);
    var forecast = seen.position().plus(seen.velocity().times(FORECAST_SECONDS));
    if (mode == Opponent.GUARD)
      return new Order(time, Action.GUARD, seen, forecast, zone.guard(forecast));
    if (time < retreatUntil - 1e-9)
      return new Order(time, Action.RETREAT, seen, forecast, order.target());
    if (order.action() == Action.RETREAT && contactStart >= 0) stuck = true;
    if (stuck) {
      if (contactStart >= 0) return new Order(time, Action.STUCK, seen, forecast, self);
      stuck = false;
    }
    if (contactStart >= 0 && time - contactStart >= 1.5) {
      retreatUntil = time + .90;
      var away = self.minus(seen.position());
      if (away.getNorm() < .01) away = new Translation2d(1, 0);
      var target = self.plus(away.times(1.30 / away.getNorm()));
      return new Order(time, Action.RETREAT, seen, forecast, zone.steer(self, target));
    }
    if (!zone.near(forecast.getX()))
      return new Order(time, Action.HOME, seen, forecast, zone.steer(self, zone.home()));
    return new Order(time, Action.PRESS, seen, forecast, zone.steer(self, forecast));
  }

  Frame finish(double time, List<Contact> contacts) {
    if (started >= 0) {
      // 多个接触点仍只算一个子步。相邻推挤之间短于 50 ms 的弹开不重置退让计时。
      for (var c : contacts)
        if (c.phase() != Phase.END && c.involves("Robot") && c.involves("Defender")) {
          if (contactStart < 0) contactStart = time;
          lastTouch = time;
          touchSeconds += ArenaModel.STEP;
          break;
        }
      if (time - lastTouch > .05) contactStart = -1;
    }
    double pressSeconds = 0;
    if (contactStart >= 0) pressSeconds = time - contactStart;
    var state = body.state();
    var p = state.pose();
    var pose = new Pose2d(p.x(), p.y(), new Rotation2d(p.yaw()));
    double grip = 0;
    for (var w : state.wheels()) grip = Math.max(grip, w.utilization());
    return new Frame(pose, state.fieldVelocity(), order, output, grip, touchSeconds, pressSeconds);
  }
}
