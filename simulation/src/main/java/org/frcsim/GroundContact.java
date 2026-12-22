// 一个车轮或一处车底接触。用接触点到质心的力臂，把冲量分给平动和三个转动自由度。
// 同一步内反复更新法向与切向冲量。消除穿入的位移单独求解，不给车增加起跳速度。
package org.frcsim;

import java.util.List;
import java.util.function.DoubleBinaryOperator;
import org.frcsim.Ramp.Touch;
import org.frcsim.SwerveChassis.BodyContact;
import org.frcsim.Vector3.Axes;

final class GroundContact {
  /** 在场地系平移，按横滚、俯仰、偏航的瞬时转轴旋转。 */
  static final class Motion {
    double x;
    double y;
    double z;
    double roll;
    double pitch;
    double yaw;
  }

  private record Direction(
      Vector3 direction, double roll, double pitch, double yaw, ChassisSpec spec) {
    static Direction at(
        Vector3 axis, Vector3 arm, Axes basis, Vector3 pitchAxis, ChassisSpec spec) {
      var torque = arm.cross(axis);
      return new Direction(
          axis, torque.dot(basis.front()), torque.dot(pitchAxis), torque.z(), spec);
    }

    double response(Direction other) {
      return direction.dot(other.direction) / spec.massKg()
          + roll * other.roll / spec.underbody().rollInertia()
          + pitch * other.pitch / spec.underbody().pitchInertia()
          + yaw * other.yaw / spec.inertia();
    }

    double project(Motion v) {
      return direction.x() * v.x
          + direction.y() * v.y
          + direction.z() * v.z
          + roll * v.roll
          + pitch * v.pitch
          + yaw * v.yaw;
    }

    void apply(Motion v, double impulse) {
      double linear = impulse / spec.massKg();
      v.x += direction.x() * linear;
      v.y += direction.y() * linear;
      v.z += direction.z() * linear;
      v.roll += roll * impulse / spec.underbody().rollInertia();
      v.pitch += pitch * impulse / spec.underbody().pitchInertia();
      v.yaw += yaw * impulse / spec.inertia();
    }
  }

  private final Touch touch;
  private final int part;
  private final Tire tire;
  private final Direction normal;
  private final Direction forward;
  private final Direction left;
  private final double inverseMass;
  private final double radius;
  private final double mu;
  private final Friction friction;
  private double impulse;
  private double correction;
  private double nextImpulse;
  private double nextCorrection;

  GroundContact(
      Touch touch,
      int part,
      Tire tire,
      Vector3 center,
      Axes basis,
      Vector3 pitchAxis,
      ChassisSpec spec,
      DoubleBinaryOperator gripScale) {
    this.touch = touch;
    this.part = part;
    this.tire = tire;
    var n = touch.normal();
    var arm = touch.point().minus(center);
    normal = Direction.at(n, arm, basis, pitchAxis, spec);
    inverseMass = normal.response(normal);
    var tangent = basis.left().cross(n);
    if (tire != null) {
      tangent = tire.axle(basis).cross(n);
      radius = spec.wheelRadius() * tangent.length();
      mu = tire.friction(gripScale, touch.point().x(), touch.point().y());
    } else {
      radius = 0;
      mu = spec.underbody().friction();
    }
    // 轮轴垂直撞向端面时转动不能驱车，切平面仍保留被动摩擦。
    if (tangent.length() < 1e-8) tangent = basis.up().cross(n);
    var along = tangent.times(1 / tangent.length());
    forward = Direction.at(along, arm, basis, pitchAxis, spec);
    left = Direction.at(n.cross(along), arm, basis, pitchAxis, spec);
    friction =
        new Friction(
            forward.response(forward) + radius * radius / spec.wheelInertia(),
            left.response(left),
            forward.response(left));
  }

  private double slip(Motion velocity) {
    double slip = -forward.project(velocity);
    if (tire != null) slip += tire.rollingSpeed(radius);
    return slip;
  }

  static void solveAll(List<GroundContact> constraints, Motion velocity, Motion shift, double dt) {
    if (constraints.isEmpty()) return;
    // 先将本段重力引起的下落量均分作迭代初值，减小窄脊上相邻支点的次序偏差。
    // 这个初值也计入累计冲量。接触正在分离时，下面的迭代会将它退还到零。
    double fall = Math.clamp(-velocity.z, 0, 9.81 * dt);
    for (var point : constraints) {
      point.impulse =
          fall
              * point.normal.spec().massKg()
              * Math.max(0, point.touch.normal().z())
              / constraints.size();
      point.normal.apply(velocity, point.impulse);
    }
    // 同一批接触点先按同一份速度分配支撑，再统一更新摩擦，避免先读的车轮独占载荷。
    // 并行投影按接触数缩小增量，支点越多越容易互相过度修正。固定迭代预算由步长对照检查。
    double weight = Math.min(1, 1.4 / constraints.size());
    for (int pass = 0; pass < Math.max(24, constraints.size() * 10); pass++) {
      for (var point : constraints) point.predict(velocity, shift, dt, weight);
      for (var point : constraints) {
        point.normal.apply(velocity, point.nextImpulse - point.impulse);
        point.normal.apply(shift, point.nextCorrection - point.correction);
        point.impulse = point.nextImpulse;
        point.correction = point.nextCorrection;
      }
      for (var point : constraints)
        point.friction.solve(
            weight * point.slip(velocity),
            -weight * point.left.project(velocity),
            point.mu * point.impulse);
      for (var point : constraints) {
        point.forward.apply(velocity, point.friction.deltaAlong());
        point.left.apply(velocity, point.friction.deltaAcross());
        if (point.tire != null) point.tire.react(point.friction.deltaAlong() * point.radius);
      }
    }
  }

  private void predict(Motion velocity, Motion shift, double dt, double weight) {
    double closing = Math.max(touch.gap(), 0) / dt;
    nextImpulse =
        Math.max(0, impulse - weight * (normal.project(velocity) + closing) / inverseMass);
    double target = Math.max(0, -touch.gap() - 1e-6) * .8;
    nextCorrection =
        Math.max(0, correction + weight * (target - normal.project(shift)) / inverseMass);
  }

  void collect(Motion velocity, VerticalMotion motion) {
    if (impulse <= 0) return;
    if (tire != null) {
      tire.accumulate(
          impulse,
          friction.magnitude(),
          mu * impulse,
          slip(velocity),
          left.project(velocity),
          touch.faces());
    } else {
      motion.support(
          new BodyContact(
              part, touch.point(), touch.normal(), touch.faces(), impulse, friction.magnitude()));
    }
  }
}
