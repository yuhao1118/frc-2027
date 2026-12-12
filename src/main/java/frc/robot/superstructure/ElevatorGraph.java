// 电梯流程：登记等待请求的状态和去上位、下位的两个动作状态，每个状态的转移与完成条件写在一起。
// 电梯目标来自状态表 SuperstructureState；这里只决定何时转移、何时完成。
package frc.robot.superstructure;

import frc.robot.superstructure.Superstructure.StageKind;
import frc.robot.superstructure.SuperstructureState.SystemState;
import org.wpilib.command3.StateMachine;
import org.wpilib.command3.StateMachine.State;

/** 电梯流程：等待请求，去上位或下位，完成后回到等待。 */
final class ElevatorGraph {
  private final Superstructure host;

  ElevatorGraph(Superstructure host) {
    this.host = host;
  }

  // ===== 第一部分：状态登记 =====

  /** 登记状态：依次给出状态、角色、完成条件。 */
  void addStates(StateMachine machine) {
    host.stage(machine, SystemState.IDLE, StageKind.IDLE, this::requestCommitted);
    host.stage(machine, SystemState.MOVE_UPPER, StageKind.ACTION, this::arrived);
    host.stage(machine, SystemState.MOVE_LOWER, StageKind.ACTION, this::arrived);
  }

  // ===== 第二部分：每个状态的转移 =====

  /** 声明转移：等待请求的状态把请求交给动作状态；动作完成后回到等待状态，动作中来了新请求立即改目标。 */
  void declareTransitions(StateMachine machine) {
    State idle = host.stageState(SystemState.IDLE);
    State moveUpper = host.stageState(SystemState.MOVE_UPPER);
    State moveLower = host.stageState(SystemState.MOVE_LOWER);

    idle.switchTo(host.idleState()).whenComplete();
    moveUpper.switchTo(host.idleState()).whenComplete();
    moveLower.switchTo(host.idleState()).whenComplete();
    moveUpper.switchTo(host.idleState()).when(this::retargeted);
    moveLower.switchTo(host.idleState()).when(this::retargeted);
  }

  // 完成条件（等待请求）：电梯复位完成并且有请求时，把请求交给动作状态。
  private boolean requestCommitted() {
    return host.elevator().isInitialized() && host.context().commit();
  }

  // 完成条件（动作）：电梯停在目标上，清除正在执行的请求。
  private boolean arrived() {
    if (!host.ready()) {
      return false;
    }
    host.context().finish();
    return true;
  }

  // 转移条件（动作中）：来了新请求，把它交给动作状态，立即改目标。
  private boolean retargeted() {
    return host.context().commit();
  }
}
