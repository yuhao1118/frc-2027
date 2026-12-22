// 为同一个平面刚体补上高度、横滚和俯仰。轮与车底共同分担载荷，脱离地面只受重力。
// 每个固定步可以在首次接触处分段，报告保留整步的最小间隙、累计冲量及全部承重点。
package org.frcsim;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.function.DoubleBinaryOperator;
import org.dyn4j.dynamics.Body;
import org.frcsim.ChassisSpec.Underbody;
import org.frcsim.GroundContact.Motion;
import org.frcsim.Ramp.Touch;
import org.frcsim.SwerveChassis.BodyContact;
import org.frcsim.SwerveChassis.Spatial;
import org.frcsim.SwerveChassis.Support;
import org.frcsim.Vector3.Axes;

final class VerticalMotion {
  private static final double SKIN = 5e-6;

  private record Site(Touch touch, int part, Tire tire) {}

  private final Body body;
  private final ChassisSpec spec;
  private final Underbody underside;
  private final Tire[] tires;
  private final double flatHeight;
  private final double reach;
  private final Motion velocity = new Motion();
  private final List<Site> sites = new ArrayList<>();
  private final List<GroundContact> constraints = new ArrayList<>();
  private final List<BodyContact> contacts = new ArrayList<>();
  private final double[] gaps;
  private final double[] impulses;
  private final double[] supports;
  private final List<Support> flatParts;

  private Vector3 center;
  private Vector3 centerVelocity;
  private Vector3 origin;
  private Vector3 angularVelocity;
  private Vector3 pitchAxis;
  private Axes basis;
  private double z;
  private double roll;
  private double pitch;
  private Motion shift;
  private boolean active;
  private boolean surveyed;
  private boolean nearRamp;
  private double firstHit;
  private double travel;
  private long step;
  private String fault = "";

  VerticalMotion(Body body, ChassisSpec spec, Tire[] tires, double yaw) {
    this.body = body;
    this.spec = spec;
    this.tires = tires;
    underside = spec.underbody();
    double wear = underside.axleHeight() - spec.wheelRadius();
    flatHeight = underside.centerHeight() - wear;
    z = flatHeight;
    double radius = 0;
    for (var w : spec.wheels()) {
      radius = Math.max(radius, Math.hypot(w.x(), w.y()) + spec.wheelRadius());
    }
    for (var p : underside.parts()) {
      radius =
          Math.max(
              radius,
              Math.hypot(Math.abs(p.x()) + p.length() / 2, Math.abs(p.y()) + p.width() / 2));
    }
    reach = radius;
    flatParts = underside.parts().stream().map(p -> new Support(p.bottom() - wear, 0, 0)).toList();
    gaps = new double[flatParts.size()];
    impulses = new double[gaps.length];
    supports = new double[gaps.length];
    updateFrame(yaw);
  }

  private void updateFrame(double yaw) {
    var xy = body.getWorldCenter();
    var planar = body.getLinearVelocity();
    velocity.x = planar.x;
    velocity.y = planar.y;
    velocity.yaw = body.getAngularVelocity();
    center = new Vector3(xy.x, xy.y, z);
    centerVelocity = new Vector3(velocity.x, velocity.y, velocity.z);
    basis = Axes.of(yaw, pitch, roll);
    pitchAxis = new Vector3(-Math.sin(yaw), Math.cos(yaw), 0);
    origin = center.minus(basis.up().times(underside.centerHeight()));
    angularVelocity =
        basis
            .front()
            .times(velocity.roll)
            .plus(pitchAxis.times(velocity.pitch))
            .plus(Vector3.UP.times(velocity.yaw));
  }

  Spatial state() {
    var bodyParts = flatParts;
    if (surveyed) {
      bodyParts = new ArrayList<>(gaps.length);
      for (int i = 0; i < gaps.length; i++)
        bodyParts.add(new Support(gaps[i], impulses[i], supports[i]));
    }
    var originVelocity = centerVelocity.plus(angularVelocity.cross(origin.minus(center)));
    return new Spatial(
        origin,
        originVelocity,
        center,
        centerVelocity,
        roll,
        pitch,
        velocity.roll,
        velocity.pitch,
        angularVelocity,
        bodyParts,
        contacts,
        fault);
  }

  void invalidate(String reason) {
    if (fault.isEmpty()) fault = "step " + step + " " + reason;
  }

  void begin(long step) {
    this.step = step;
    contacts.clear();
    surveyed = false;
    Arrays.fill(gaps, Double.POSITIVE_INFINITY);
    Arrays.fill(impulses, 0);
    Arrays.fill(supports, 0);
  }

  boolean active() {
    return active;
  }

  double sweep(List<Ramp> ramps, double remaining) {
    // 用质心和最外点的速度保守筛选。即使刚离开坡，也必须继续检查落地。
    travel =
        (centerVelocity.length()
                    + angularVelocity.length() * (reach + underside.centerHeight())
                    + 25 * remaining)
                * remaining
            + SKIN;
    firstHit = remaining;
    if (!active && !nearAny(ramps)) return remaining;
    scan(ramps);
    if (nearRamp) active = true;
    // 切分只用于捕获接触，防止浮点噪声制造零时长的步。
    return Math.min(remaining, Math.max(.00005, firstHit));
  }

  private boolean nearAny(List<Ramp> ramps) {
    for (var ramp : ramps) {
      if (ramp.near(origin, reach + travel)) return true;
    }
    return false;
  }

  private void scan(List<Ramp> ramps) {
    surveyed = true;
    sites.clear();
    nearRamp = false;
    double radius = spec.wheelRadius();
    for (int i = 0; i < tires.length; i++) {
      var wheel = spec.wheels().get(i);
      var hub = origin.plus(basis.rotate(wheel.x(), wheel.y(), underside.axleHeight()));
      var floor = new Vector3(hub.x(), hub.y(), 0);
      wheelSite(new Touch(floor, Vector3.UP, hub.z() - radius, Ramp.FLOOR), tires[i]);
      for (var ramp : ramps) {
        if (ramp.near(hub, radius + Math.max(hub.z() - radius, travel))) {
          wheelSite(ramp.wheel(hub, radius), tires[i]);
        }
      }
    }
    for (int i = 0; i < gaps.length; i++) {
      var box = new BoxContact(underside.parts().get(i), origin, basis);
      double floor = box.floorGap();
      gaps[i] = Math.min(gaps[i], floor);
      if (floor <= travel) {
        for (var touch : box.floor(travel)) bodySite(touch, i);
      }
      for (var ramp : ramps) {
        if (!ramp.near(box.center(), box.radius() + Math.max(floor, travel))) continue;
        double distance = box.separation(ramp);
        gaps[i] = box.clearance(ramp, gaps[i]);
        if (distance > travel) continue;
        nearRamp = true;
        var patch = box.patch(ramp);
        if (patch.isEmpty()) {
          // 分离轴给出的余量在斜切两个角时是下界，先走到可能相遇的位置再查。
          if (distance <= 0) invalidate("硬件接触面缺失 " + underside.parts().get(i).name());
          anticipate(distance, box.center(), box.normal());
        }
        for (var touch : patch) bodySite(touch, i);
      }
    }
  }

  private void wheelSite(Touch touch, Tire tire) {
    tire.measure(touch.gap());
    if (touch.gap() > travel) return;
    if (touch.faces() != Ramp.FLOOR) nearRamp = true;
    if (touch.gap() < -.003) invalidate("轮胎穿入 " + touch.gap());
    if (imminent(touch)) sites.add(new Site(touch, -1, tire));
    else anticipate(touch.gap(), touch.point(), touch.normal());
  }

  private void bodySite(Touch touch, int part) {
    if (touch.gap() < -.003)
      invalidate("车底穿入 " + underside.parts().get(part).name() + " " + touch.gap());
    if (imminent(touch)) sites.add(new Site(touch, part, null));
    else anticipate(touch.gap(), touch.point(), touch.normal());
  }

  private boolean imminent(Touch touch) {
    if (touch.gap() <= SKIN) return true;
    if (touch.gap() > .00015) return false;
    var speed = centerVelocity.plus(angularVelocity.cross(touch.point().minus(center)));
    return Math.abs(speed.dot(touch.normal())) < .08;
  }

  private void anticipate(double gap, Vector3 point, Vector3 normal) {
    var speed = centerVelocity.plus(angularVelocity.cross(point.minus(center)));
    double closing = -speed.dot(normal);
    if (closing > 0 && gap < closing * firstHit) firstHit = gap / closing;
  }

  double solve(double dt, DoubleBinaryOperator gripScale) {
    velocity.z -= 9.81 * dt;
    shift = new Motion();
    constraints.clear();
    for (var site : sites) {
      constraints.add(
          new GroundContact(
              site.touch(), site.part(), site.tire(), center, basis, pitchAxis, spec, gripScale));
    }
    GroundContact.solveAll(constraints, velocity, shift, dt);
    if (!Double.isFinite(
        velocity.x
            + velocity.y
            + velocity.z
            + velocity.yaw
            + velocity.pitch
            + velocity.roll
            + shift.x
            + shift.y
            + shift.z
            + shift.yaw
            + shift.pitch
            + shift.roll)) {
      invalidate("接触求解非有限");
      throw new ArithmeticException(fault);
    }
    for (var point : constraints) point.collect(velocity, this);
    body.translate(shift.x, shift.y);
    body.rotateAboutCenter(shift.yaw);
    body.setLinearVelocity(velocity.x, velocity.y);
    body.setAngularVelocity(velocity.yaw);
    return shift.yaw;
  }

  void support(BodyContact contact) {
    contacts.add(contact);
    impulses[contact.part()] += contact.normalImpulse();
    supports[contact.part()] += contact.normalImpulse() * contact.normal().z();
  }

  void finish(double dt, double yaw) {
    if (active) {
      z += velocity.z * dt + shift.z;
      roll += velocity.roll * dt + shift.roll;
      pitch += velocity.pitch * dt + shift.pitch;
      if (Math.max(Math.abs(roll), Math.abs(pitch)) > Math.toRadians(30)) invalidate("倾角超过 30°");
    }
    updateFrame(yaw);
  }

  void end(List<Ramp> ramps) {
    if (!active) return;
    // 末姿态也查一次，不能把最后一个落地步的穿入拖到下一批报告。
    scan(ramps);
    if (nearRamp
        || Math.abs(z - flatHeight) > .00002
        || Math.abs(velocity.z) > .001
        || Math.abs(roll) + Math.abs(pitch) > .00002
        || Math.abs(velocity.roll) + Math.abs(velocity.pitch) > .001) return;
    // 仅四轮已在平地稳定支撑时退回原来的静载算法。
    for (var tire : tires) if (tire.state().normalImpulse() <= 1e-6) return;
    roll = 0;
    pitch = 0;
    z = flatHeight;
    velocity.roll = 0;
    velocity.pitch = 0;
    velocity.z = 0;
    active = false;
    updateFrame(body.getTransform().getRotationAngle());
  }
}
