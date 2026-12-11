// 机构共用的运动计时：停在目标上多久了，这一步以来可运动了多久。电梯、手臂和 intake 的到位与超时查询都用它。
// 时间来自机构注入的时钟，回放时按日志时间重算。
package frc.robot.subsystems;

import java.util.function.DoubleSupplier;

/** 运动计时：到位后的稳定时间，以及不被限制时的可运动时间。 */
public final class MotionTimer {
  private final DoubleSupplier clock;
  private final double settleSeconds;

  private double settledSinceSec = Double.NaN;
  private double lastTickSec = Double.NaN;
  private double movableSec;

  public MotionTimer(DoubleSupplier clock, double settleSeconds) {
    this.clock = clock;
    this.settleSeconds = settleSeconds;
  }

  /** 进入新的一步时调用一次：稳定时间和可运动时间清零。 */
  public void restart() {
    settledSinceSec = Double.NaN;
    lastTickSec = clock.getAsDouble();
    movableSec = 0.0;
  }

  /** 每周期调用一次：停在目标上并连续保持稳定时间以上，才返回 true。稳定时间只在调用时推进。 */
  public boolean settled(boolean onTarget) {
    if (!onTarget) {
      settledSinceSec = Double.NaN;
      return false;
    }
    if (Double.isNaN(settledSinceSec)) {
      settledSinceSec = clock.getAsDouble();
    }
    return clock.getAsDouble() - settledSinceSec >= settleSeconds;
  }

  /** 每周期调用一次：被限制住的机构不累计可运动时间。 */
  public void tick(boolean held) {
    double now = clock.getAsDouble();
    double secondsSinceLastTick = now - lastTickSec;
    if (!held && secondsSinceLastTick > 0.0) {
      movableSec += secondsSinceLastTick;
    }
    lastTickSec = now;
  }

  /** 可运动时间是否已经超过时限。 */
  public boolean expired(double timeoutSeconds) {
    return movableSec > timeoutSeconds;
  }
}
