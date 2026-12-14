// 上层流程的根图装配：把各条业务流程装配成一张根图，提供请求入口、停止状态和状态日志。
// 这里直接使用 WPILib 的状态机，不为状态另建枚举或映射表；具体的业务状态和转移写在各自的流程文件里。
// 状态的命令来自机构：机构提供基础的原子命令，这里只决定有哪些状态、何时转移。
package frc.robot.superstructure;

import frc.robot.subsystems.elevator.Elevator;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.StateMachine;
import org.wpilib.command3.StateMachine.State;

/** 上层流程的根图：长期存在，每次 OpMode.start 调一次 buildRootGraph 得到新的根图。 */
public final class Superstructure {
  private final Elevator elevator;
  private final ElevatorContext context = new ElevatorContext();

  // 当前状态的名称：进入状态时更新。
  private String stateName = "IDLE";

  public Superstructure(Elevator elevator) {
    this.elevator = elevator;
  }

  // ===== 请求：只记录，等待请求的状态读到后提交 =====

  /** 遥控绑定调用：请求只记录，等待请求的状态读到后交给动作状态。电梯复位完成前按键被丢弃，见 acceptsRequests。 */
  public void requestUpper() {
    if (acceptsRequests()) {
      context.requestUpper();
    }
  }

  public void requestLower() {
    if (acceptsRequests()) {
      context.requestLower();
    }
  }

  /** 是否接受电梯的请求。复位期间按键被丢弃，复位完成后要重新按键，复位期间按的键不会在复位后补执行； 故障锁定期间照常接受，因为离开停止状态、重新开始复位都需要一个新的请求。 */
  private boolean acceptsRequests() {
    return elevator.isInitialized() || elevator.inFault();
  }

  // ===== 根图 =====

  /** OpMode.start 调一次：清掉上一轮的请求，把各条流程装配成新的根图。 */
  public Command buildRootGraph() {
    StateMachine machine = new StateMachine("Superstructure");
    context.discardPending();

    // 停止状态由这里提供：各条流程出故障时都转到它。电梯零输出，来了新请求才结束；
    // 进入时清掉待处理的请求，恢复需要一个新的请求。
    State stopped =
        machine.addState(
            elevator.stop().until(context::hasPending).named("Superstructure/FAULT_LATCHED"));
    stopped.onEnter(context::discardPending);
    stopped.onEnter(() -> enterState("FAULT_LATCHED"));

    // 每条流程把自己的状态和转移加进根图，并返回流程的入口状态。
    State entry = new ElevatorGraph(elevator, context, this).addTo(machine, stopped);
    machine.setInitialState(entry);

    // 根图：外层只等待状态机；根图整体被取消时电梯零输出。状态之间交接不停输出。
    return Command.noRequirements(coroutine -> coroutine.await(machine))
        .whenCanceled(elevator::handleDisabled)
        .named("SuperstructureRoot");
  }

  // ===== 日志与观测 =====

  /** 进入一个状态：记下状态名并写日志。流程文件在状态的 onEnter 里调用。 */
  void enterState(String name) {
    stateName = name;
    Logger.recordOutput("Superstructure/State", name);
  }

  /** 当前状态的名称，测试与观测用。 */
  String stateName() {
    return stateName;
  }
}
