// 同步计算各车轮胎力。预求、载荷转移复算与最终接触都在同一组位姿上。
// 首次预求没有支撑的点不主动给力。最终仍按实际接触载荷复核冲量。
package org.frcsim.physics;

import java.util.List;

final class MujocoTireContacts {
  private MujocoTireContacts() {}

  // 即将卸载时，极小的冲量残差仍可能明显超过当地抓地上限，绝对量和比例都要收敛。
  static boolean withinGrip(double force, double limit, double dt) {
    if (force <= limit) {
      return true;
    }
    double excess = force - limit;
    return excess * dt < 1e-8 && excess < limit * 1e-6;
  }

  static void apply(Mujoco world, List<SwerveChassis> cars, int count, double dt) {
    var rows = world.tires;

    for (int attempt = 0; attempt < 8; attempt++) {
      boolean changed = false;

      for (int k = 0; k < count * Mujoco.TIRE; k += Mujoco.TIRE) {
        int axis = (int) rows.get(k);

        if (axis < 0 || rows.get(k + 1) <= 0) {
          continue;
        }

        var car = cars.get(axis / 4);

        // 第一轮用未施加轮胎力时的支撑力。驱动和制动会改变各轮载荷，后续轮次改用上次试算结果。
        double load = rows.get(k + 1);

        if (attempt != 0) {
          load = rows.get(k + 9);
        }

        double along = rows.get(k + 2);
        double projected = rows.get(k + 10) * dt;

        if (car.driving(axis % 4)) {
          along += projected;
        }

        var force =
            car.spec
                .wheelDynamics()
                .tire()
                .loaded(
                    car.spec.grip(axis % 4) * load,
                    along,
                    rows.get(k + 3),
                    rows.get(k + 4),
                    rows.get(k + 5),
                    dt);

        if (load > 0
            && Math.abs(force.rolling() - rows.get(k + 6))
                    + Math.abs(force.lateral() - rows.get(k + 7))
                    + Math.abs(force.aligning() - rows.get(k + 8))
                < 1e-6) {
          continue;
        }
        if (load == 0 && rows.get(k + 6) == 0 && rows.get(k + 7) == 0) {
          continue;
        }

        rows.put(k + 6, force.rolling());
        rows.put(k + 7, force.lateral());
        rows.put(k + 8, force.aligning());
        changed = true;
      }

      if (!changed) {
        break;
      }

      world.tryForces();
    }

    // 每轮收敛后按实际支撑复核。即使试算力的变化很小，卸载时仍可能超限。
    for (int pass = 0; pass < 8 + count; pass++) {
      boolean clipped = false;

      for (int k = 0; k < count * Mujoco.TIRE; k += Mujoco.TIRE) {
        int axis = (int) rows.get(k);

        if (axis < 0) {
          continue;
        }

        double force = Math.hypot(rows.get(k + 6), rows.get(k + 7));
        double limit = cars.get(axis / 4).spec.grip(axis % 4) * rows.get(k + 9);

        if (withinGrip(force, limit, dt)) {
          continue;
        }

        double scale = .99 * limit / force;

        if (pass >= 3) {
          scale *= .8;
        }

        // 支点恰好切换时，单个点可能没有稳定的正解。只撤去该点，复核其余接触。
        if (pass >= 8) {
          scale = 0;
        }

        rows.put(k + 6, rows.get(k + 6) * scale);
        rows.put(k + 7, rows.get(k + 7) * scale);
        rows.put(k + 8, rows.get(k + 8) * scale);
        clipped = true;
      }

      if (!clipped) {
        return;
      }

      world.tryForces();
    }
  }
}
