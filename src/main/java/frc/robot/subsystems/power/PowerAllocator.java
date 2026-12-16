// 按优先级分配电流，同级按需求等比缩减。
// 必要负载各自保底，预算不足时按保底比例降额。
package frc.robot.subsystems.power;

final class PowerAllocator {
  enum Priority {
    ESSENTIAL,
    HIGH,
    NORMAL,
    LOW
  }

  record Request(Priority priority, double amps, double floor) {
    Request {
      if (!Double.isFinite(amps) || amps < 0 || !Double.isFinite(floor) || floor < 0) {
        throw new IllegalArgumentException("Invalid power request");
      }
    }

    double minimum() {
      if (priority == Priority.ESSENTIAL) return Math.min(amps, floor);
      return 0;
    }
  }

  record Allocation(double[] granted, boolean shortfall) {
    double scale(int index, double requested) {
      if (requested == 0) return 1;
      return granted[index] / requested;
    }
  }

  static Allocation allocate(double budget, Request... requests) {
    double[] grants = new double[requests.length];
    for (Priority level : Priority.values()) {
      double total = 0;
      double minimum = 0;
      for (Request request : requests) {
        if (request.priority() != level) continue;
        total += request.amps();
        minimum += request.minimum();
      }
      if (total == 0) continue;
      if (minimum > budget) {
        for (int i = 0; i < requests.length; i++) {
          grants[i] = requests[i].minimum() * (budget / minimum);
        }
        return new Allocation(grants, true);
      }
      // 固定低于保底的负载，再为其余负载重新计算比例。
      double available = Math.min(total, budget);
      boolean changed;
      do {
        changed = false;
        for (int i = 0; i < requests.length; i++) {
          Request request = requests[i];
          if (request.priority() != level || grants[i] > 0) continue;
          if (request.minimum() > request.amps() * (available / total)) {
            grants[i] = request.minimum();
            available = Math.max(0, available - grants[i]);
            total -= request.amps();
            changed = true;
          }
        }
      } while (changed && total > 0);
      for (int i = 0; i < requests.length; i++) {
        Request request = requests[i];
        if (request.priority() != level) continue;
        if (grants[i] == 0 && total > 0)
          grants[i] = request.amps() * Math.min(1, available / total);
        budget = Math.max(0, budget - grants[i]);
      }
    }
    return new Allocation(grants, false);
  }
}
