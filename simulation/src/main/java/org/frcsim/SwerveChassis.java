// 四个转向轮通过有限的地面冲量推动车体。调用方提供轮轴转矩和实际舵角。
// 车体和轮轴的速度独立演化，碰撞或空转后由同一接触模型重新建立滚动。
package org.frcsim;

import java.util.Arrays;
import java.util.Collections;
import java.util.List;
import java.util.function.DoubleBinaryOperator;
import org.dyn4j.dynamics.Body;
import org.dyn4j.geometry.Geometry;
import org.dyn4j.geometry.Mass;
import org.dyn4j.geometry.Vector2;
import org.frcsim.Arena.Pose;
import org.frcsim.Arena.Velocity;

public final class SwerveChassis {
  public record Input(double azimuth, double torqueNm) {
    public Input {
      if (!Double.isFinite(azimuth) || !Double.isFinite(torqueNm)) {
        throw new IllegalArgumentException("舵角和轮端转矩须为有限值");
      }
    }
  }

  public record WheelState(
      double radians,
      double radiansPerSecond,
      double longitudinalSlip,
      double lateralSlip,
      double normalNewtons,
      double tractionImpulse,
      double gripLimit,
      double gap,
      double normalImpulse,
      int faces) {
    public double utilization() {
      if (gripLimit == 0) return 0;
      return tractionImpulse / gripLimit;
    }
  }

  /** 一步内的硬件接触。部件序号与 Underbody.parts 一致，冲量单位为 N·s。 */
  public record BodyContact(
      int part,
      Vector3 point,
      Vector3 normal,
      int faces,
      double normalImpulse,
      double tangentImpulse) {}

  public record Support(double gap, double normalImpulse, double upwardImpulse) {}

  /** 机身原点、质心及角速度均用场地坐标。角度与角速度用弧度和弧度每秒。 */
  public record Spatial(
      Vector3 origin,
      Vector3 originVelocity,
      Vector3 center,
      Vector3 centerVelocity,
      double roll,
      double pitch,
      double rollRate,
      double pitchRate,
      Vector3 angularVelocity,
      List<Support> parts,
      List<BodyContact> contacts,
      String firstFault) {
    public Spatial {
      parts = List.copyOf(parts);
      contacts = List.copyOf(contacts);
    }
  }

  /** 蓝方场地坐标的位姿与速度，及车身坐标速度。航向和轮轴角度连续。 */
  public record State(
      Pose pose,
      Velocity fieldVelocity,
      Velocity robotVelocity,
      List<WheelState> wheels,
      Spatial spatial) {
    public State {
      wheels = List.copyOf(wheels);
    }

    public int groundedMask() {
      int mask = 0;
      for (int i = 0; i < wheels.size(); i++) {
        if (wheels.get(i).normalImpulse() > 1e-6) mask |= 1 << i;
      }
      return mask;
    }
  }

  private final Body body;
  private final Tire[] tires;
  private final VerticalMotion vertical;
  private List<Input> inputs = Collections.nCopies(4, new Input(0, 0));
  private double yaw;

  SwerveChassis(Body body, ChassisSpec spec, Pose start, Velocity initial) {
    this.body = body;
    body.addFixture(
        Geometry.createRectangle(spec.length(), spec.width()),
        1,
        spec.bumperFriction(),
        spec.restitution());
    body.setMass(new Mass(new Vector2(), spec.massKg(), spec.inertia()));
    body.setLinearDamping(0);
    body.setAngularDamping(0);
    body.setAtRestDetectionEnabled(false);
    body.setBullet(true);
    yaw = start.yaw();
    body.rotate(yaw);
    body.translate(start.x(), start.y());
    body.setLinearVelocity(initial.vx(), initial.vy());
    body.setAngularVelocity(initial.omega());
    tires = spec.wheels().stream().map(wheel -> new Tire(spec, wheel, body)).toArray(Tire[]::new);
    vertical = new VerticalMotion(body, spec, tires, yaw);
  }

  public void drive(List<Input> commands) {
    if (commands.size() != 4) throw new IllegalArgumentException("每台车需要四个轮端输入");
    inputs = List.copyOf(commands);
  }

  public State state() {
    var center = body.getWorldCenter();
    var velocity = body.getLinearVelocity();
    var local = body.getLocalVector(velocity);
    return new State(
        new Pose(center.x, center.y, yaw),
        new Velocity(velocity.x, velocity.y, body.getAngularVelocity()),
        new Velocity(local.x, local.y, body.getAngularVelocity()),
        Arrays.stream(tires).map(Tire::state).toList(),
        vertical.state());
  }

  void begin(double dt, long step) {
    for (var tire : tires) tire.begin(dt);
    vertical.begin(step);
  }

  double sweep(List<Ramp> ramps, double remaining) {
    return vertical.sweep(ramps, remaining);
  }

  void exhaustBudget() {
    vertical.invalidate("步内接触分段超限");
  }

  void applyTraction(double dt, DoubleBinaryOperator gripScale) {
    try {
      for (int i = 0; i < tires.length; i++) tires[i].predict(inputs.get(i), dt);
    } catch (ArithmeticException failure) {
      vertical.invalidate(failure.getMessage());
      throw failure;
    }
    if (vertical.active()) {
      yaw += vertical.solve(dt, gripScale);
      return;
    }
    for (var tire : tires) tire.prepareFlat(dt, gripScale);
    // 前后交替，避免始终偏爱第一只轮。每轮在本步的累计冲量始终受同一摩擦圆限制。
    for (int pass = 0; pass < 8; pass++) {
      for (var tire : tires) tire.solveFlat();
      for (int i = tires.length - 1; i >= 0; i--) tires[i].solveFlat();
    }
  }

  void end(List<Ramp> ramps) {
    vertical.end(ramps);
  }

  void finish(double dt) {
    yaw += body.getChangeInOrientation();
    for (var tire : tires) tire.finish(dt);
    vertical.finish(dt, yaw);
  }
}
