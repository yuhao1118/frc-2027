// 电梯流程：这条业务流程的全部状态和转移，直接使用 WPILib 的状态机，不为状态另建枚举或映射表。
// 状态的命令由 Superstructure 的模板生成（waiting、moving）；这里只决定有哪些状态、何时转移、何时完成。
package frc.robot.superstructure;

import frc.robot.superstructure.ElevatorContext.Request;
import java.util.function.Supplier;
import org.wpilib.command3.StateMachine;
import org.wpilib.command3.StateMachine.State;

/** 电梯流程：等待请求，去上位或下位，完成后回到等待。 */
final class ElevatorGraph {
  private final ElevatorContext context;

  ElevatorGraph(ElevatorContext context) {
    this.context = context;
  }

  /** 把这条流程加进根图：声明状态、故障转移和业务转移，返回流程的入口状态。 */
  State addTo(StateMachine machine, Superstructure host, State stopped) {
    // 1. 状态：每个状态一个命令，命令由宿主类的模板生成，状态名写在命令名里。
    State idle = machine.addState(host.waiting("IDLE", context::commit));
    State moveToUpper =
        machine.addState(host.moving("MOVE_UPPER", SuperstructureConstants.UPPER_METERS));
    State moveToLower =
        machine.addState(host.moving("MOVE_LOWER", SuperstructureConstants.LOWER_METERS));

    // 2. 故障转移：这条流程的任何状态检测到故障，都转入停止状态。
    // 全局转移先声明：同一周期内多条转移同时成立时，先声明的生效。
    machine.switchFromAny(idle, moveToUpper, moveToLower).to(stopped).when(host::faulted);

    // 3. 业务转移。
    Supplier<State> requestedAction =
        () -> {
          if (context.current() == Request.UPPER) {
            return moveToUpper;
          }
          return moveToLower;
        };
    // 等待请求的状态完成时，转到请求对应的动作状态。
    idle.switchTo(requestedAction).whenComplete();
    // 动作完成后回到等待；动作中来了新请求，立即转到新请求对应的动作状态。
    moveToUpper.switchTo(idle).whenComplete();
    moveToUpper.switchTo(requestedAction).when(context::commit);
    moveToLower.switchTo(idle).whenComplete();
    moveToLower.switchTo(requestedAction).when(context::commit);
    // 停止状态在有新请求时结束，回到等待状态。
    stopped.switchTo(idle).whenComplete();
    return idle;
  }
}
