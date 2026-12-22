// 一个接触点的两个切向共用同一摩擦圆，轮胎和被动滑板使用相同的约束。
// 每次迭代重新求允许的总冲量。支撑减小时也会撤回上轮多给的牵引。
package org.frcsim;

final class Friction {
  private final double alongResponse;
  private final double acrossResponse;
  private final double coupling;
  private double along;
  private double across;
  private double deltaAlong;
  private double deltaAcross;

  Friction(double alongResponse, double acrossResponse, double coupling) {
    this.alongResponse = alongResponse;
    this.acrossResponse = acrossResponse;
    this.coupling = coupling;
  }

  void solve(double rollSlip, double sideSlip, double budget) {
    if (budget == 0) {
      update(0, 0);
      return;
    }
    double roll = along * alongResponse + across * coupling + rollSlip;
    double side = across * acrossResponse + along * coupling + sideSlip;
    double regularizer = 0;
    if (outside(roll, side, 0, budget)) {
      // 超出摩擦圆时求约束乘子，保持纵向与横向共享抓地力。
      double low = 0;
      double high = Math.hypot(roll, side) / budget;
      for (int i = 0; i < 18; i++) {
        double mid = (low + high) / 2;
        if (outside(roll, side, mid, budget)) low = mid;
        else high = mid;
      }
      regularizer = high;
    }
    double determinant =
        (alongResponse + regularizer) * (acrossResponse + regularizer) - coupling * coupling;
    update(
        ((acrossResponse + regularizer) * roll - coupling * side) / determinant,
        ((alongResponse + regularizer) * side - coupling * roll) / determinant);
  }

  private void update(double nextAlong, double nextAcross) {
    deltaAlong = nextAlong - along;
    deltaAcross = nextAcross - across;
    along = nextAlong;
    across = nextAcross;
  }

  double deltaAlong() {
    return deltaAlong;
  }

  double deltaAcross() {
    return deltaAcross;
  }

  double magnitude() {
    return Math.hypot(along, across);
  }

  private boolean outside(double roll, double side, double extra, double budget) {
    double determinant = (alongResponse + extra) * (acrossResponse + extra) - coupling * coupling;
    double longitudinal = (acrossResponse + extra) * roll - coupling * side;
    double lateral = (alongResponse + extra) * side - coupling * roll;
    double limit = budget * determinant;
    return longitudinal * longitudinal + lateral * lateral > limit * limit;
  }
}
