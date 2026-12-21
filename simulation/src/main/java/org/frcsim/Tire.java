// 一只轮的滚动和侧滑约束。接地点同时受车身平移、自转和轮轴旋转影响。
// 解出摩擦圆内使相对滑动最小的冲量，只把本轮迭代的增量传给刚体和轮轴。
package org.frcsim;

import java.util.function.DoubleBinaryOperator;
import org.dyn4j.dynamics.Body;
import org.dyn4j.geometry.Vector2;
import org.frcsim.ChassisSpec.Wheel;
import org.frcsim.SwerveChassis.Input;
import org.frcsim.SwerveChassis.WheelState;

final class Tire {
  private final ChassisSpec spec;
  private final Body body;
  private final Vector2 location;
  private final double normal;
  private Vector2 point;
  private Vector2 forward;
  private Vector2 left;
  private double azimuth;
  private double angle;
  private double speed;
  private double oldSpeed;
  private double budget;
  private double rollImpulse;
  private double sideImpulse;
  private double rollResponse;
  private double sideResponse;
  private double coupling;

  Tire(ChassisSpec spec, Wheel wheel, Body body) {
    this.spec = spec;
    this.body = body;
    location = new Vector2(wheel.x(), wheel.y());
    normal = spec.massKg() * 9.81 * wheel.loadFraction();
    orient(0);
  }

  private void orient(double azimuth) {
    point = body.getWorldPoint(location);
    forward = body.getWorldVector(new Vector2(Math.cos(azimuth), Math.sin(azimuth)));
    left = new Vector2(-forward.y, forward.x);
  }

  void predict(Input input, double dt, DoubleBinaryOperator gripScale) {
    azimuth = input.azimuth();
    orient(azimuth);
    double surface = gripScale.applyAsDouble(point.x, point.y);
    if (!Double.isFinite(surface) || surface < 0) throw new IllegalArgumentException("地面摩擦倍率无效");
    budget = normal * spec.friction() * surface * dt;
    rollImpulse = 0;
    sideImpulse = 0;
    oldSpeed = speed;
    double free = speed + input.torqueNm() * dt / spec.wheelInertia();
    // 轴承阻力只能消耗动量，不能把静止的轮反推。
    double loss = spec.bearingDragNm() * dt / spec.wheelInertia();
    speed = free - Math.clamp(free, -loss, loss);
    var arm = body.getWorldCenter().to(point);
    double rollArm = arm.cross(forward);
    double sideArm = arm.cross(left);
    rollResponse =
        1 / spec.massKg()
            + rollArm * rollArm / spec.inertia()
            + spec.wheelRadius() * spec.wheelRadius() / spec.wheelInertia();
    sideResponse = 1 / spec.massKg() + sideArm * sideArm / spec.inertia();
    coupling = rollArm * sideArm / spec.inertia();
  }

  void solve() {
    if (budget == 0) return;
    var velocity = body.getLinearVelocity(point);
    // 去掉本轮前次迭代的贡献，保留另外三轮造成的运动。
    double roll =
        rollImpulse * rollResponse
            + sideImpulse * coupling
            + speed * spec.wheelRadius()
            - velocity.dot(forward);
    double side = sideImpulse * sideResponse + rollImpulse * coupling - velocity.dot(left);
    double regularizer = 0;
    if (outside(roll, side, 0)) {
      // 超出摩擦圆时求约束乘子，保持纵向与横向共享抓地力。
      double low = 0;
      double high = Math.hypot(roll, side) / budget;
      for (int i = 0; i < 18; i++) {
        double mid = (low + high) / 2;
        if (outside(roll, side, mid)) low = mid;
        else high = mid;
      }
      regularizer = high;
    }
    double determinant =
        (rollResponse + regularizer) * (sideResponse + regularizer) - coupling * coupling;
    double nextRoll = ((sideResponse + regularizer) * roll - coupling * side) / determinant;
    double nextSide = ((rollResponse + regularizer) * side - coupling * roll) / determinant;
    double change = nextRoll - rollImpulse;
    var impulse = forward.product(change).add(left.product(nextSide - sideImpulse));
    body.applyImpulse(impulse, point);
    speed -= change * spec.wheelRadius() / spec.wheelInertia();
    rollImpulse = nextRoll;
    sideImpulse = nextSide;
  }

  private boolean outside(double roll, double side, double extra) {
    double determinant = (rollResponse + extra) * (sideResponse + extra) - coupling * coupling;
    double along = (sideResponse + extra) * roll - coupling * side;
    double across = (rollResponse + extra) * side - coupling * roll;
    double limit = budget * determinant;
    return along * along + across * across > limit * limit;
  }

  void finish(double dt) {
    angle += (oldSpeed + speed) * dt / 2;
    // 刚体刚刚完成积分，按新轮位报告滑速。
    orient(azimuth);
  }

  WheelState state() {
    var velocity = body.getLinearVelocity(point);
    return new WheelState(
        angle,
        speed,
        speed * spec.wheelRadius() - velocity.dot(forward),
        velocity.dot(left),
        normal,
        Math.hypot(rollImpulse, sideImpulse),
        budget);
  }
}
