// 上下文：电梯流程长期存在的状态——待处理的请求和正在执行的请求。请求只在这里保存，流程读取它。
package frc.robot.superstructure;

/** 电梯流程的上下文：待处理的请求和正在执行的请求。 */
final class ElevatorContext {
  /** 电梯请求：去上位或下位。 */
  enum Request {
    UPPER,
    LOWER
  }

  // 待处理的请求：后来的替换先到的。正在执行的请求：等待状态提交后才有，动作完成时清除。
  private Request pending;
  private Request current;

  void requestUpper() {
    pending = Request.UPPER;
  }

  void requestLower() {
    pending = Request.LOWER;
  }

  /** 把待处理的请求交给动作状态；没有待处理的请求时返回 false。 */
  boolean commit() {
    if (pending == null) {
      return false;
    }
    current = pending;
    pending = null;
    return true;
  }

  /** 动作完成：清除正在执行的请求。 */
  void finish() {
    current = null;
  }

  boolean hasPending() {
    return pending != null;
  }

  /** 进入停止状态时清掉待处理的请求：恢复需要一个新的请求。 */
  void discardPending() {
    pending = null;
  }

  /** 正在执行的请求；等待请求的状态里没有正在执行的请求，此时为 null。 */
  Request current() {
    return current;
  }
}
