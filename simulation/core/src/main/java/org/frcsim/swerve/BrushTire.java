// 按 Team 195 的刷毛模型计算单个轮地接触点的切向力。输入为接触点的滑动速度，停车时也有定义。
// 纵向加减速和侧向转弯共享抓地上限。模型来源、初值与实车验证范围见 simulation/README.md。
package org.frcsim.swerve;

public record BrushTire(
    double longitudinalStiffness, double lateralStiffness, double creepSpeed, double trail) {
  public BrushTire {
    if (!(longitudinalStiffness > 0 && lateralStiffness > 0 && creepSpeed >= 0 && trail >= 0)
        || !Double.isFinite(longitudinalStiffness + lateralStiffness + creepSpeed + trail)) {
      throw new IllegalArgumentException("轮胎刚度、低速过渡和回正力臂无效");
    }
  }

  /** 纵向和侧向单位为 N，回正力矩为 N·m。 */
  public record Force(double rolling, double lateral, double aligning) {
    static final Force NONE = new Force(0, 0, 0);

    Force scaled(double factor) {
      return new Force(rolling * factor, lateral * factor, aligning * factor);
    }
  }

  Force force(double maxForce, double along, double across) {
    if (maxForce <= 0) {
      return Force.NONE;
    }

    double x = -longitudinalStiffness * along;
    double y = -lateralStiffness * across;
    double demand = Math.hypot(x, y);

    if (demand == 0) {
      return Force.NONE;
    }

    double scale = Math.min(1, maxForce / demand);

    if (creepSpeed > 0) {
      scale *= Math.min(1, Math.hypot(along, across) / creepSpeed);
    }

    double used = Math.min(1, demand * scale / maxForce);
    return new Force(x * scale, y * scale, -trail * y * scale * (1 - used));
  }

  // 在轮轴很轻时，显式阻尼会在一个子步内反转轮速。用无胎力的
  // 纵滑预测值求解 v = v0 + dt * Fx(v) / m，再按相同上限保护两轴。
  public Force loaded(
      double maxForce,
      double along,
      double across,
      double rollingMass,
      double lateralMass,
      double dt) {
    if (maxForce <= 0) {
      return Force.NONE;
    }
    if (rollingMass <= 0 || along == 0) {
      return atContact(maxForce, along, across, rollingMass, lateralMass, dt);
    }

    double magnitude = Math.abs(along);
    double high = magnitude;
    double low = Math.max(0, high - maxForce * dt / rollingMass);

    for (int i = 0; i < 14; i++) {
      double mid = (low + high) / 2;
      double reaction = Math.abs(force(maxForce, mid, across).rolling) * dt / rollingMass;

      if (mid + reaction > magnitude) {
        high = mid;
      } else {
        low = mid;
      }
    }

    var force = force(maxForce, Math.copySign((low + high) / 2, along), across);
    return limit(force, along, across, rollingMass, lateralMass, dt);
  }

  // 限制本步冲量，避免低速下轮胎力把滑动方向推反。每个方向都用当前接触点的有效质量。
  Force atContact(
      double maxForce,
      double along,
      double across,
      double rollingMass,
      double lateralMass,
      double dt) {
    Force force = force(maxForce, along, across);
    return limit(force, along, across, rollingMass, lateralMass, dt);
  }

  private static Force limit(
      Force force, double along, double across, double rollingMass, double lateralMass, double dt) {
    double scale =
        Math.min(
            bound(force.rolling, along, rollingMass, dt),
            bound(force.lateral, across, lateralMass, dt));

    if (scale >= 1) {
      return force;
    }

    return force.scaled(scale);
  }

  private static double bound(double force, double slip, double mass, double dt) {
    if (mass <= 0 || force == 0) {
      return 1;
    }

    return mass * Math.abs(slip) / (dt * Math.abs(force));
  }
}
