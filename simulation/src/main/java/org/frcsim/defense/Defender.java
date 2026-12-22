// 用同一个物理世界驱动陪练车。控制只见自己的状态和至少 150 ms 前的对车位置、速度。
// 固定侧撞不读对车位置。每个子步按上个时刻作决定，碰撞发生后只更新接触记录。
package org.frcsim.defense;

import java.util.ArrayDeque;
import java.util.List;
import org.frcsim.physics.ChassisSpec;
import org.frcsim.physics.MujocoWorld.Contact;
import org.frcsim.physics.MujocoWorld.Phase;
import org.frcsim.physics.MujocoWorld.Point;
import org.frcsim.physics.SwerveChassis;
import org.frcsim.physics.SwerveChassis.State;
import org.frcsim.power.Battery;

public final class Defender {
  public enum Opponent {
    OFF,
    GUARD,
    PRESS,
    FIXED,
    PUSH
  }

  public interface Zone {
    Point home();

    Point guard(Point forecast);

    boolean near(double x);

    Point steer(Point self, Point goal);
  }

  private static final double DECISION_SECONDS = .1;
  private static final double SIGHT_DELAY = .15;
  private static final double FORECAST_SECONDS = .4;

  public enum Action {
    DISABLED,
    WAIT,
    CROSS,
    PUSH,
    BRAKE,
    HOME,
    GUARD,
    PRESS,
    RETREAT,
    STUCK
  }

  public record Observation(double time, Point position, Point velocity) {}

  public record Order(double time, Action action, Observation seen, Point forecast, Point target) {}

  public record Frame(
      State car,
      Order order,
      DefenderDrive.Output drive,
      double grip,
      double touchSeconds,
      double pressSeconds) {}

  private final SwerveChassis body;
  private final ChassisSpec chassis;
  private final DefenderDrive drive;
  private final Opponent mode;
  private final Zone zone;
  private final double step;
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

  public Defender(SwerveChassis body, ChassisSpec spec, Opponent mode, Zone zone, double step) {
    if (mode == Opponent.OFF || !(step > 0)) throw new IllegalArgumentException("陪练车模式或步长无效");
    this.body = body;
    this.chassis = spec;
    this.mode = mode;
    this.zone = zone;
    this.step = step;
    drive = new DefenderDrive(body, spec, Battery.Spec.agm(.015));
  }

  public ChassisSpec chassis() {
    return chassis;
  }

  public void apply(double time, boolean enabled, SwerveChassis robot) {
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
      output = drive.drive(step, false, 0, 0);
      return;
    }
    if (started < 0) {
      started = time;
      nextDecision = time;
      touchSeconds = 0;
    }
    if (mode != Opponent.FIXED && mode != Opponent.PUSH) observe(time, robot.state());
    var p = body.state().pose();
    var self = new Point(p.x(), p.y());
    if (time + 1e-9 >= nextDecision) {
      order = decide(time, self);
      nextDecision += DECISION_SECONDS;
    }
    var request =
        switch (order.action()) {
          case PUSH -> new Point(3, 0);
          case CROSS -> new Point(0, 3);
          case DISABLED, BRAKE, WAIT, STUCK -> new Point(0, 0);
          default -> order.target().minus(self).times(2);
        };
    output = drive.drive(step, true, request.x(), request.y());
  }

  private void observe(double time, SwerveChassis.State state) {
    var p = state.pose();
    var v = state.fieldVelocity();
    history.addLast(new Observation(time, new Point(p.x(), p.y()), new Point(v.vx(), v.vy())));
    // 队首始终保留最后一个已经足够老的样本。
    while (history.getFirst().time() + SIGHT_DELAY + step <= time + 1e-9) history.removeFirst();
  }

  private Order decide(double time, Point self) {
    if (mode == Opponent.PUSH) {
      // 追尾试验只用启动后的时钟，不观察前车是否离地。
      Action action = Action.PUSH;
      if (time - started >= 1.6 - 1e-9) action = Action.BRAKE;
      return new Order(time, action, null, self, self);
    }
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
      if (away.norm() < .01) away = new Point(1, 0);
      var target = self.plus(away.times(1.30 / away.norm()));
      return new Order(time, Action.RETREAT, seen, forecast, zone.steer(self, target));
    }
    if (!zone.near(forecast.x()))
      return new Order(time, Action.HOME, seen, forecast, zone.steer(self, zone.home()));
    return new Order(time, Action.PRESS, seen, forecast, zone.steer(self, forecast));
  }

  public Frame finish(double time, List<Contact> contacts) {
    if (started >= 0) {
      // 多个接触点仍只算一个子步。相邻推挤之间短于 50 ms 的弹开不重置退让计时。
      for (var c : contacts)
        if (c.phase() != Phase.END && c.involves("Robot") && c.involves("Defender")) {
          if (contactStart < 0) contactStart = time;
          lastTouch = time;
          touchSeconds += step;
          break;
        }
      if (time - lastTouch > .05) contactStart = -1;
    }
    double pressSeconds = 0;
    if (contactStart >= 0) pressSeconds = time - contactStart;
    var state = body.state();
    double grip = 0;
    for (var w : state.wheels()) grip = Math.max(grip, w.utilization());
    return new Frame(state, order, output, grip, touchSeconds, pressSeconds);
  }
}
