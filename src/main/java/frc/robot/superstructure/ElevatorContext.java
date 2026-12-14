// 上下文：电梯流程长期存在的状态——待处理的请求和已提交的请求。请求只在这里保存，流程读取它。
// 请求遥控只负责记录，提交发生在离开能收到请求的状态时；进入停止状态会清掉还没提交的请求。
package frc.robot.superstructure;

/** 电梯流程的上下文：待处理的请求和已提交的请求。 */
final class ElevatorContext {
  /** 电梯请求：去上位或下位。 */
  enum Request {
    UPPER,
    LOWER
  }

  // 待处理的请求：后来的替换先到的。已提交的请求：离开等待请求的状态或动作状态时提交，转移目标读取它。
  private Request pending;
  private Request current;

  void requestUpper() {
    pending = Request.UPPER;
  }

  void requestLower() {
    pending = Request.LOWER;
  }

  boolean hasPending() {
    return pending != null;
  }

  /** 提交待处理的请求：没有待处理的请求时什么也不做。 */
  void commit() {
    if (pending == null) {
      return;
    }
    current = pending;
    pending = null;
  }

  /** 进入停止状态时清掉待处理的请求：恢复需要一个新的请求。 */
  void discardPending() {
    pending = null;
  }

  /** 已提交的请求；等待请求的状态提交之前为 null。 */
  Request current() {
    return current;
  }
}
