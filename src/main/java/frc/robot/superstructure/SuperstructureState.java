// 状态表：上层流程有哪些状态，每个状态让电梯做什么。状态的转移和完成条件不在这里，写在流程文件里。
package frc.robot.superstructure;

/** 状态表：四个状态和每个状态的电梯目标。 */
public final class SuperstructureState {
  /** 上层流程的状态：一个枚举值是业务上的一步。 */
  public enum SystemState {
    IDLE,
    MOVE_UPPER,
    MOVE_LOWER,
    FAULT_LATCHED
  }

  /** 一个状态的电梯目标：电梯要去的高度（米）。 */
  public record StageTargets(double elevatorMeters) {}

  /** 每个状态让电梯做什么。等待请求的状态保持当前的高度；停止状态不写目标，高度不参与。 */
  public static StageTargets targets(SystemState state, double currentMeters) {
    return switch (state) {
      case IDLE, FAULT_LATCHED -> new StageTargets(currentMeters);
      case MOVE_UPPER -> new StageTargets(SuperstructureConstants.UPPER_METERS);
      case MOVE_LOWER -> new StageTargets(SuperstructureConstants.LOWER_METERS);
    };
  }

  private SuperstructureState() {}
}
