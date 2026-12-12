// 上层流程的根图宿主：持有电梯和上下文，提供状态命令的模板、停止状态、故障转移和日志。
// 它不认识具体的业务状态：每个状态的目标在状态表，转移和完成条件由流程文件登记。
// 每个状态命令的顺序固定：测量（到位、超时）→ 判断完成条件 → 写目标。
package frc.robot.superstructure;

import frc.robot.subsystems.elevator.Elevator;
import frc.robot.superstructure.SuperstructureState.SystemState;
import java.util.EnumMap;
import java.util.Map;
import java.util.function.BooleanSupplier;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.StateMachine;
import org.wpilib.command3.StateMachine.State;

/** 上层流程的根图宿主：长期存在，每次 OpMode.start 调一次 buildRootGraph 得到新的根图。 */
public final class Superstructure {
  /** 状态在流程里的角色，决定宿主类对它的通用处理。 */
  public enum StageKind {
    /** 等待请求：不检查运动超时。 */
    IDLE,
    /** 机构动作：检查运动超时。 */
    ACTION
  }

  /** 故障原因，日志与诊断用。 */
  public enum FaultReason {
    NONE,
    MECHANISM_DISCONNECT,
    RESET_TIMEOUT,
    MOTION_TIMEOUT
  }

  private final Elevator elevator;
  private final ElevatorContext context = new ElevatorContext();

  // 流程登记的状态：状态对应的节点和它的角色。
  private final Map<SystemState, State> states = new EnumMap<>(SystemState.class);
  private final Map<SystemState, StageKind> kinds = new EnumMap<>(SystemState.class);

  private SystemState state = SystemState.FAULT_LATCHED;
  // 这一步的电梯目标（米），电梯复位后锁定。
  private double stageTargetMeters;
  private boolean targetLocked;
  // 本周期的到位结果。
  private boolean currentReady;
  // 本周期是否检测到故障：根图据此从任何非停止状态转入停止状态。
  private boolean faulted;
  private FaultReason faultReason = FaultReason.NONE;

  public Superstructure(Elevator elevator) {
    this.elevator = elevator;
  }

  // ===== 请求：只记录，由等待请求的状态提交 =====

  /** 遥控绑定调用：请求只记录，等待请求的状态读到后提交给动作状态。 */
  public void requestUpper() {
    context.requestUpper();
  }

  public void requestLower() {
    context.requestLower();
  }

  // ===== 根图 =====

  /** OpMode.start 调一次：清掉上一轮的请求，构造新的根图。 */
  public Command buildRootGraph() {
    states.clear();
    kinds.clear();
    context.discardPending();

    StateMachine machine = new StateMachine("Superstructure");
    State stopped = machine.addState(stoppedCommand());
    states.put(SystemState.FAULT_LATCHED, stopped);
    ElevatorGraph flow = new ElevatorGraph(this);
    flow.addStates(machine);
    machine.setInitialState(states.get(SystemState.IDLE));

    // 全局转移先声明：同一周期内多条转移同时成立时，先声明的生效。
    machine.switchFromAny(allExceptStopped()).to(stopped).when(() -> faulted);
    flow.declareTransitions(machine);
    // 停止状态在有新请求时结束，回到等待状态。
    stopped.switchTo(states.get(SystemState.IDLE)).whenComplete();

    // 外层只等待状态机；根图整体被取消时电梯零输出。状态之间交接不停输出。
    return Command.noRequirements(coroutine -> coroutine.await(machine))
        .whenCanceled(this::stopAll)
        .named("SuperstructureRoot");
  }

  private State[] allExceptStopped() {
    return states.keySet().stream()
        .filter(id -> id != SystemState.FAULT_LATCHED)
        .map(states::get)
        .toArray(State[]::new);
  }

  /** 登记一个状态：命令占用电梯，每周期先测量、再判断完成条件、最后写目标。离开只靠流程声明的转移。 */
  void stage(StateMachine machine, SystemState state, StageKind kind, BooleanSupplier completes) {
    kinds.put(state, kind);
    states.put(state, machine.addState(stageCommand(state, completes)));
  }

  // ===== 状态命令的固定顺序 =====

  private Command stageCommand(SystemState state, BooleanSupplier completes) {
    return Command.requiring(elevator)
        .executing(
            coroutine -> {
              enterStage(state);
              while (true) {
                measureStage();
                if (faulted) {
                  // 故障当周期已零输出；停在这里，根图随即转入停止状态。
                  coroutine.park();
                } else {
                  boolean finished = completes.getAsBoolean();
                  writeStageOutputs();
                  if (finished) {
                    return;
                  }
                  coroutine.yield();
                }
              }
            })
        .named("Superstructure/" + state.name());
  }

  private void enterStage(SystemState next) {
    state = next;
    faulted = false;
    faultReason = FaultReason.NONE;
    currentReady = false;
    // 电梯复位后读数才可信，这一步的目标在复位后才锁定。
    if (elevator.isInitialized()) {
      lockStageTarget();
    }
  }

  /** 锁定这一步的目标：等待请求的状态因此保持锁定时的位置。 */
  private void lockStageTarget() {
    stageTargetMeters =
        SuperstructureState.targets(state, elevator.positionMeters()).elevatorMeters();
    targetLocked = true;
    elevator.startMotion();
  }

  // 测量：推进复位、检查故障、读到位结果、计时。检测到故障时置 faulted 并零输出。
  private void measureStage() {
    // 有限行程的机构先复位，复位完成后读数才可信。
    elevator.resetPosition();
    if (!elevator.connected()) {
      handleFault(FaultReason.MECHANISM_DISCONNECT);
      return;
    }
    if (elevator.isResetTimedOut()) {
      handleFault(FaultReason.RESET_TIMEOUT);
      return;
    }
    // 进入状态时还没复位的目标，在复位完成后的第一个周期锁定。
    if (!targetLocked && elevator.isInitialized()) {
      lockStageTarget();
    }

    // 复位没完成时电梯算被限制：不算到位，也不累计可运动时间。
    boolean held = !elevator.isInitialized();
    currentReady = !held && elevator.atTarget(stageTargetMeters);
    elevator.tickMotion(held);
    // 等待请求的状态保持位置，不是运动，不检查运动超时。
    if (kinds.get(state) == StageKind.ACTION && elevator.motionTimedOut(stageTargetMeters)) {
      handleFault(FaultReason.MOTION_TIMEOUT);
    }
  }

  private void writeStageOutputs() {
    if (targetLocked) {
      elevator.applyGoal(stageTargetMeters);
    }
    recordOutputs();
  }

  private void handleFault(FaultReason reason) {
    faulted = true;
    faultReason = reason;
    elevator.handleDisabled();
    recordOutputs();
  }

  // 根图整体被取消（禁用、切换模式或被抢占）：电梯零输出。
  private void stopAll() {
    elevator.handleDisabled();
  }

  // 停止状态：电梯零输出。进入时清掉待处理的请求，等新的请求才回到等待状态。
  private Command stoppedCommand() {
    return Command.requiring(elevator)
        .executing(
            coroutine -> {
              state = SystemState.FAULT_LATCHED;
              context.discardPending();
              while (!context.hasPending()) {
                elevator.handleDisabled();
                recordOutputs();
                coroutine.yield();
              }
              faulted = false;
            })
        .named("Superstructure/FAULT_LATCHED");
  }

  // ===== 流程使用的节点与查询 =====

  /** 当前根图里某个状态对应的节点。 */
  State stageState(SystemState state) {
    return states.get(state);
  }

  /** 按上下文里正在执行的请求选出等待状态或动作状态，在转移发生时才读取。 */
  Supplier<State> idleState() {
    return () -> states.get(context.stateForCurrent());
  }

  /** 本周期的到位结果：电梯停在目标上并稳定。 */
  boolean ready() {
    return currentReady;
  }

  Elevator elevator() {
    return elevator;
  }

  ElevatorContext context() {
    return context;
  }

  // ===== 日志 =====

  private void recordOutputs() {
    Logger.recordOutput("Superstructure/State", state.name());
    Logger.recordOutput("Superstructure/FaultReason", faultReason.name());
  }

  /** 当前状态，测试与观测用。 */
  SystemState state() {
    return state;
  }
}
