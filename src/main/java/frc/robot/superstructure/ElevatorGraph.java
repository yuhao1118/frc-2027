// 电梯流程：这条业务流程的全部状态和转移，直接使用 WPILib 的状态机，不为状态另建枚举或映射表。
// 状态的命令直接用电梯机构的基础命令组成；这里只决定有哪些状态、何时转移。
package frc.robot.superstructure;

import frc.robot.subsystems.elevator.Elevator;
import frc.robot.superstructure.Superstructure.Goal;
import java.util.function.Supplier;
import org.wpilib.command3.StateMachine;
import org.wpilib.command3.StateMachine.State;

/** 电梯流程：等待请求，去上位或下位，完成后回到等待。 */
final class ElevatorGraph {
  private final Elevator elevator;
  private final ElevatorContext context;

  // 根图：进入状态时由它记录状态名。
  private final Superstructure root;

  ElevatorGraph(Elevator elevator, ElevatorContext context, Superstructure root) {
    this.elevator = elevator;
    this.context = context;
    this.root = root;
  }

  /** 把这条流程加进根图：声明状态、故障转移和业务转移，返回流程的入口状态。 */
  State addTo(StateMachine machine, State stopped) {
    // 1. 状态：每个状态一个命令，命令直接用电梯的基础命令组成。
    // 等待请求：保持当前位置，来了请求就结束。
    State idle =
        machine.addState(elevator.hold().until(context::hasPending).named("Superstructure/IDLE"));
    State moveToUpper = machine.addState(elevator.moveTo(SuperstructureConstants.UPPER_METERS));
    State moveToLower = machine.addState(elevator.moveTo(SuperstructureConstants.LOWER_METERS));

    idle.onEnter(() -> root.enterState("IDLE"));
    moveToUpper.onEnter(() -> root.enterState("MOVE_UPPER"));
    moveToLower.onEnter(() -> root.enterState("MOVE_LOWER"));

    // 离开能收到请求的状态时提交请求；退出回调先于计算下一个状态执行。
    idle.onExit(context::commit);
    moveToUpper.onExit(this::leaveMove);
    moveToLower.onExit(this::leaveMove);

    // 2. 故障转移：这条流程的任何状态检测到故障，都转入停止状态。
    // 全局转移先声明：同一周期内多条转移同时成立时，先声明的生效。
    machine.switchFromAny(idle, moveToUpper, moveToLower).to(stopped).when(elevator::inFault);

    // 3. 业务转移。
    Supplier<State> requestedAction =
        () -> {
          if (elevator.inFault()) {
            return stopped;
          }
          if (context.current() == null || context.current().isFinished()) {
            return idle;
          }
          if (context.current().goal == Goal.UPPER) {
            return moveToUpper;
          }

          return moveToLower;
        };

    // 等待请求的状态在请求到来时结束，转到请求对应的动作状态。
    idle.switchTo(requestedAction).whenComplete();

    // 动作完成后回到等待；动作中来了新请求，立即转到新请求对应的动作状态。
    machine.switchFromAny(moveToUpper, moveToLower).to(idle).when(context::withdrawn);
    moveToUpper.switchTo(idle).whenComplete();
    moveToUpper.switchTo(requestedAction).when(context::hasPending);
    moveToLower.switchTo(idle).whenComplete();
    moveToLower.switchTo(requestedAction).when(context::hasPending);

    // 停止状态在有新请求时结束，回到等待状态。
    stopped.switchTo(idle).whenComplete();
    return idle;
  }

  private void leaveMove() {
    if (!elevator.inFault()) {
      context.leaveMove(elevator.motionComplete());
    }
  }
}
