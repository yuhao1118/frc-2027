// 轮轴自己积分角速、转角和损耗，所有接地点的滚动反力都传回这一根轴。
// 平路沿用静载解。进坡、腾空和托底由 GroundContact 按实际支撑分配抓地。
package org.frcsim;

import java.util.function.DoubleBinaryOperator;
import org.dyn4j.dynamics.Body;
import org.dyn4j.geometry.Vector2;
import org.frcsim.ChassisSpec.Wheel;
import org.frcsim.SwerveChassis.Input;
import org.frcsim.SwerveChassis.WheelState;
import org.frcsim.Vector3.Axes;

final class Tire {
  private final ChassisSpec spec;
  private final Body body;
  private final Vector2 location;
  private final double staticLoad;
  private Vector2 point;
  private Vector2 forward;
  private Vector2 left;
  private double azimuth;
  private double angle;
  private double speed;
  private double oldSpeed;
  private Friction flat;
  private double flatLimit;
  private double stepSeconds;
  private double normalImpulse;
  private double traction;
  private double gripLimit;
  private double gap;
  private double rollSlip;
  private double sideSlip;
  private int faces;

  Tire(ChassisSpec spec, Wheel wheel, Body body) {
    this.spec = spec;
    this.body = body;
    location = new Vector2(wheel.x(), wheel.y());
    staticLoad = spec.massKg() * 9.81 * wheel.loadFraction();
  }

  void begin(double dt) {
    stepSeconds = dt;
    normalImpulse = 0;
    traction = 0;
    gripLimit = 0;
    rollSlip = 0;
    sideSlip = 0;
    gap = Double.POSITIVE_INFINITY;
    faces = 0;
  }

  void measure(double distance) {
    gap = Math.min(gap, distance);
  }

  void accumulate(
      double impulse, double shear, double budget, double roll, double side, int surface) {
    normalImpulse += impulse;
    traction += shear;
    gripLimit += budget;
    rollSlip += roll * impulse;
    sideSlip += side * impulse;
    if (impulse > 0) faces |= surface;
  }

  void predict(Input input, double dt) {
    azimuth = input.azimuth();
    oldSpeed = speed;
    double free = speed + input.torqueNm() * dt / spec.wheelInertia();
    double loss = spec.bearingDragNm() * dt / spec.wheelInertia();
    double predicted = free - Math.clamp(free, -loss, loss);
    if (!Double.isFinite(spec.wheelInertia() * predicted * predicted))
      throw new ArithmeticException("轮轴动能非有限");
    speed = predicted;
    flat = null;
  }

  Vector3 axle(Axes basis) {
    return basis.rotate(-Math.sin(azimuth), Math.cos(azimuth), 0);
  }

  double rollingSpeed(double radius) {
    return speed * radius;
  }

  void react(double torqueImpulse) {
    speed -= torqueImpulse / spec.wheelInertia();
  }

  double friction(DoubleBinaryOperator gripScale, double x, double y) {
    double surface = gripScale.applyAsDouble(x, y);
    if (!Double.isFinite(surface) || surface < 0) throw new IllegalArgumentException("地面摩擦倍率无效");
    return spec.friction() * surface;
  }

  private void orient() {
    point = body.getWorldPoint(location);
    forward = body.getWorldVector(new Vector2(Math.cos(azimuth), Math.sin(azimuth)));
    left = new Vector2(-forward.y, forward.x);
  }

  void prepareFlat(double dt, DoubleBinaryOperator gripScale) {
    orient();
    measure(0);
    flatLimit = staticLoad * friction(gripScale, point.x, point.y) * dt;
    var arm = body.getWorldCenter().to(point);
    double rollArm = arm.cross(forward);
    double sideArm = arm.cross(left);
    flat =
        new Friction(
            1 / spec.massKg()
                + rollArm * rollArm / spec.inertia()
                + spec.wheelRadius() * spec.wheelRadius() / spec.wheelInertia(),
            1 / spec.massKg() + sideArm * sideArm / spec.inertia(),
            rollArm * sideArm / spec.inertia());
  }

  void solveFlat() {
    if (flatLimit == 0) return;
    var velocity = body.getLinearVelocity(point);
    flat.solve(
        rollingSpeed(spec.wheelRadius()) - velocity.dot(forward), -velocity.dot(left), flatLimit);
    var impulse = forward.product(flat.deltaAlong()).add(left.product(flat.deltaAcross()));
    body.applyImpulse(impulse, point);
    react(flat.deltaAlong() * spec.wheelRadius());
  }

  void finish(double dt) {
    angle += (oldSpeed + speed) * dt / 2;
    if (flat != null) {
      orient();
      var velocity = body.getLinearVelocity(point);
      accumulate(
          staticLoad * dt,
          flat.magnitude(),
          flatLimit,
          rollingSpeed(spec.wheelRadius()) - velocity.dot(forward),
          velocity.dot(left),
          Ramp.FLOOR);
    }
  }

  WheelState state() {
    double load = staticLoad;
    if (stepSeconds > 0) load = normalImpulse / stepSeconds;
    double roll = 0;
    double side = 0;
    if (normalImpulse > 0) {
      roll = rollSlip / normalImpulse;
      side = sideSlip / normalImpulse;
    }
    return new WheelState(
        angle, speed, roll, side, load, traction, gripLimit, gap, normalImpulse, faces);
  }
}
