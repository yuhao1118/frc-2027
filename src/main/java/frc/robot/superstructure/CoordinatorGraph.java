// 协调状态与全局转移：取消、切换手臂侧，以及从任何状态出发的取消、切模式、切侧和故障。
// 停止状态的命令也在这里登记，它在遥控使能、动作键全部松开并出现新请求后回到 Idle。
package frc.robot.superstructure;

import frc.robot.superstructure.SuperstructureState.SystemState;
import org.wpilib.command3.StateMachine;
import org.wpilib.command3.StateMachine.State;

/** 协调状态、停止状态与四条全局转移。 */
final class CoordinatorGraph {
  private final Superstructure superstructure;

  CoordinatorGraph(Superstructure superstructure) {
    this.superstructure = superstructure;
  }

  /** 取消和切换手臂侧两个状态。 */
  void addStates(StateMachine machine) {
    // 取消：收回到车内安全姿态，到位即结束；排队的请求随下一状态的 Idle 提交。
    superstructure.addStage(machine, SystemState.CANCEL, ActionKey.NONE, superstructure::ready);
    superstructure.addStage(
        machine, SystemState.SIDE_CHANGE, ActionKey.NONE, superstructure::sideChangeStep);
  }

  /** 全局转移。同一个周期内多条转移同时成立时先声明的生效，所以先于各模式的状态内转移声明： 故障、B 取消、X 与方向键请求、Back 切侧。 */
  void declareGlobalTransitions(StateMachine machine) {
    State stopped = superstructure.stageState(SystemState.FAULT_LATCHED);
    State cancel = superstructure.stageState(SystemState.CANCEL);
    State sideChange = superstructure.stageState(SystemState.SIDE_CHANGE);

    // 故障：手柄或机构断连、运动或物料超时。
    machine.switchFromAny(superstructure.allExcept()).to(stopped).when(superstructure::faulted);

    // B 取消。取消状态本身不重复触发。
    machine
        .switchFromAny(superstructure.allExcept(SystemState.CANCEL))
        .to(cancel)
        .when(superstructure.onKey(superstructure::cancelPressed));

    // X 与方向键请求：动作中先安全回收，回收完成时提交；Idle 状态在自己的命令里当周期提交。
    machine
        .switchFromAny(
            superstructure.allExcept(
                SystemState.CANCEL,
                SystemState.CORAL_IDLE,
                SystemState.ALGAE_IDLE,
                SystemState.ALGAE_REST))
        .to(cancel)
        .when(superstructure.onKey(superstructure.selection()::hasPendingSelection));

    // Back 切换手臂侧。
    machine
        .switchFromAny(superstructure.allExcept(SystemState.CANCEL, SystemState.SIDE_CHANGE))
        .to(sideChange)
        .when(superstructure.onKey(superstructure::sideChangePressed));
  }

  /** 协调状态的出口：取消、切侧和停止状态完成后都回到按归属选出的 Idle。 */
  void declareTransitions() {
    superstructure
        .stageState(SystemState.CANCEL)
        .switchTo(superstructure.idleState())
        .whenComplete();
    superstructure
        .stageState(SystemState.SIDE_CHANGE)
        .switchTo(superstructure.idleState())
        .whenComplete();
    superstructure
        .stageState(SystemState.FAULT_LATCHED)
        .switchTo(superstructure.idleState())
        .whenComplete();
  }
}
