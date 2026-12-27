// 只保留当前和待处理两次电梯请求，后来者替换未执行的请求。
// 结果跟随请求对象，旧请求的调用者不会读到下一次动作的完成状态。
package frc.robot.superstructure;

import frc.robot.superstructure.Superstructure.Action;
import frc.robot.superstructure.Superstructure.Status;

final class ElevatorContext {
  private Action pending;
  private Action current;

  void submit(Action action) {
    if (pending != null) {
      pending.transition(Status.SUPERSEDED, "REPLACED");
    }

    pending = action;
  }

  boolean hasPending() {
    return pending != null;
  }

  Action current() {
    return current;
  }

  Action latest() {
    if (pending != null) {
      return pending;
    }

    return current;
  }

  void commit() {
    if (pending == null) {
      return;
    }

    if (current != null) {
      current.transition(Status.SUPERSEDED, "REPLACED");
    }

    current = pending;
    pending = null;
    current.transition(Status.RUNNING, "MOVING");
  }

  void leaveMove(boolean completed) {
    if (completed) {
      // 自然完成回到 IDLE，让它处理同一周期收到的新请求。
      current.transition(Status.SUCCESS, "NONE");
    } else if (!withdrawn()) {
      commit();
    }
  }

  boolean withdrawn() {
    return current != null && current.status() == Status.CANCELLED;
  }

  void withdraw(Action action) {
    if (action == pending) {
      pending = null;
    } else if (action != current) {
      return;
    }

    action.transition(Status.CANCELLED, "WITHDRAWN");
  }

  void clear(Status result, String reason) {
    if (current != null) {
      current.transition(result, reason);
    }

    if (pending != null) {
      pending.transition(result, reason);
    }

    current = null;
    pending = null;
  }
}
