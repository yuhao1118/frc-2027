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
      double gripLimit) {
    public double utilization() {
      if (gripLimit == 0) return 0;
      return tractionImpulse / gripLimit;
    }
  }

  /** 蓝方场地坐标的位姿与速度，及车身坐标速度。航向和轮轴角度连续。 */
  public record State(
      Pose pose, Velocity fieldVelocity, Velocity robotVelocity, List<WheelState> wheels) {
    public State {
      wheels = List.copyOf(wheels);
    }
  }

  private final Body body;
  private final Tire[] tires;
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
        Arrays.stream(tires).map(Tire::state).toList());
  }

  void applyTraction(double dt, DoubleBinaryOperator gripScale) {
    for (int i = 0; i < tires.length; i++) tires[i].predict(inputs.get(i), dt, gripScale);
    // 前后交替，避免始终偏爱第一只轮。每轮在本步的累计冲量始终受同一摩擦圆限制。
    for (int pass = 0; pass < 8; pass++) {
      for (var tire : tires) tire.solve();
      for (int i = tires.length - 1; i >= 0; i--) tires[i].solve();
    }
  }

  void finish(double dt) {
    yaw += body.getChangeInOrientation();
    for (var tire : tires) tire.finish(dt);
  }
}
