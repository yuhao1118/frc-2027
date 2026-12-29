// 将实际回调间隔换成固定物理子步。余数带到下次，超出预算的完整步单独计入丢时。
// 由设备更新线程独占。宿主应在主线程连同物理状态一起读取统计快照。
package org.frcsim.physics;

public final class StepClock {
  private final double step;
  private final int maxSteps;
  private double remainder;
  private long skipped;

  public StepClock(double stepSeconds, int maxSteps) {
    if (!(stepSeconds > 0 && stepSeconds <= .02) || maxSteps < 1) {
      throw new IllegalArgumentException("无效子步预算");
    }

    this.step = stepSeconds;
    this.maxSteps = maxSteps;
  }

  public int advance(double elapsedSeconds) {
    if (!Double.isFinite(elapsedSeconds) || elapsedSeconds < 0) {
      throw new IllegalArgumentException("时间必须单调");
    }

    remainder += elapsedSeconds;
    long whole = (long) Math.floor((remainder + 1e-12) / step);
    remainder = Math.max(0, remainder - whole * step);
    int count = (int) Math.min(maxSteps, whole);
    skipped += whole - count;

    return count;
  }

  public double pendingSeconds() {
    return remainder;
  }

  public double droppedSeconds() {
    return step * skipped;
  }
}
