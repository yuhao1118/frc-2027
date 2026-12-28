// 上层流程的根图装配：把各条业务流程装配成一张根图，提供请求入口、停止状态和状态日志。
// 这里直接使用 WPILib 的状态机，不为状态另建枚举或映射表；具体的业务状态和转移写在各自的流程文件里。
// 状态的命令来自机构：机构提供基础的原子命令，这里只决定有哪些状态、何时转移。
package frc.robot.superstructure;

import frc.robot.subsystems.elevator.Elevator;
import frc.robot.subsystems.elevator.Elevator.Fault;
import frc.robot.subsystems.power.PowerProfile;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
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

  public enum Status {
    PENDING,
    RUNNING,
    SUCCESS,
    REJECTED,
    SUPERSEDED,
    CANCELLED,
    FAULT
  }

  public enum Goal {
    UPPER(SuperstructureConstants.UPPER_METERS),
    LOWER(SuperstructureConstants.LOWER_METERS);

    final double meters;

    Goal(double meters) {
      this.meters = meters;
    }
  }

  /** 单次请求的结果和撤回入口。成功是历史结论，当前能否继续还要复核位置。 */
  public final class Action {
    final Goal goal;
    private Status status = Status.PENDING;
    private String reason = "PENDING";

    private Action(Goal goal) {
      this.goal = goal;
    }

    void transition(Status result, String cause) {
      if (!isFinished()) {
        status = result;
        reason = cause;
      }
    }

    public Status status() {
      return status;
    }

    public boolean isFinished() {
      return status != Status.RUNNING && status != Status.PENDING;
    }

    public boolean succeeded() {
      return status == Status.SUCCESS;
    }

    public String reason() {
      return reason;
    }

    public String blockedBy() {
      if (isFinished() && !succeeded()) {
        return reason;
      }

      String unavailable = unavailableReason();

      if (!unavailable.equals("NONE")) {
        return unavailable;
      }
      if (context.latest() != this) {
        return "REPLACED";
      }
      if (succeeded() && !elevator.stillAt(goal.meters)) {
        return "LEFT_TARGET";
      }

      return reason;
    }

    public boolean ready() {
      return succeeded() && blockedBy().equals("NONE");
    }

    public void withdraw() {
      context.withdraw(this);
    }
  }

  private Command graph;
  private Action rejected;
  private String loggedStatus;
  private String loggedBlocker;

  public void requestUpper() {
    submit(Goal.UPPER, true);
  }

  public void requestLower() {
    submit(Goal.LOWER, true);
  }

  /** 自动程序只提交一次，拒绝后不排队，也不主动解除故障。 */
  public Action request(Goal goal) {
    return submit(goal, false);
  }

  /** 待处理请求尚未接管机构，不能替换正在执行的动作意图。 */
  public PowerProfile powerIntent() {
    var action = context.current();

    boolean lifting =
        action != null && action.status() == Status.RUNNING && action.goal == Goal.UPPER;

    if (lifting && elevator.isEnabled() && unavailableReason().equals("NONE")) {
      return PowerProfile.ELEVATOR_UP;
    }

    return PowerProfile.NORMAL;
  }

  public String unavailableReason() {
    if (graph == null || !Scheduler.getDefault().isScheduledOrRunning(graph)) {
      return "NO_ROOT";
    }

    Fault fault = elevator.faultReason();

    if (fault != Fault.NONE) {
      return fault.name();
    }
    if (!elevator.isInitialized()) {
      return "RESETTING";
    }

    return "NONE";
  }

  private Action submit(Goal goal, boolean manual) {
    Action action = new Action(goal);
    String reason = unavailableReason();
    boolean recover = manual && elevator.inFault() && !reason.equals("NO_ROOT");

    if (!recover && !reason.equals("NONE")) {
      action.transition(Status.REJECTED, reason);
      rejected = action;
      return action;
    }

    rejected = null;
    context.submit(action);
    return action;
  }

  /** 只读控制已经使用的结果，变化时才记录。 */
  public void publishStatus() {
    if (rejected != null) {
      logStatus(rejected.status().name(), rejected.reason());
      rejected = null;
      return;
    }

    Action action = context.latest();

    if (action == null) {
      logStatus("IDLE", unavailableReason());
    } else {
      logStatus(action.status().name(), action.blockedBy());
    }
  }

  private void logStatus(String status, String blocker) {
    if (!status.equals(loggedStatus)) {
      Logger.recordOutput("Superstructure/RequestStatus", status);
      loggedStatus = status;
    }

    if (!blocker.equals(loggedBlocker)) {
      Logger.recordOutput("Superstructure/BlockedBy", blocker);
      loggedBlocker = blocker;
    }
  }

  // ===== 根图 =====

  /** OpMode.start 调一次：清掉上一轮的请求，把各条流程装配成新的根图。 */
  public Command buildRootGraph() {
    StateMachine machine = new StateMachine("Superstructure");
    rejected = null;
    context.clear(Status.CANCELLED, "RESTART");

    // 停止状态由这里提供：各条流程出故障时都转到它。电梯零输出，来了新请求才结束；
    // 进入时清掉待处理的请求，恢复需要一个新的请求。
    State stopped =
        machine.addState(
            elevator.stop().until(context::hasPending).named("Superstructure/FAULT_LATCHED"));
    stopped.onEnter(() -> context.clear(Status.FAULT, elevator.faultReason().name()));
    stopped.onEnter(() -> enterState("FAULT_LATCHED"));

    // 每条流程把自己的状态和转移加进根图，并返回流程的入口状态。
    State entry = new ElevatorGraph(elevator, context, this).addTo(machine, stopped);
    machine.setInitialState(entry);

    // 根图：外层只等待状态机；根图整体被取消时电梯零输出。状态之间交接不停输出。
    graph =
        Command.noRequirements(coroutine -> coroutine.await(machine))
            .whenExited(
                () -> {
                  context.clear(Status.CANCELLED, "CANCELLED");
                  elevator.handleDisabled();
                })
            .named("SuperstructureRoot");
    return graph;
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
