// 上层流程的根图：有哪些状态、每个状态做什么、状态之间怎么转移，都写在 buildRootGraph 里，直接使用 WPILib 的状态机。
// 所有状态的命令共用一个模板 stateCommand，每周期按固定顺序运行：测量 → 判断完成条件 → 写目标。
// 出现故障时，任何非停止状态都转入停止状态。
package frc.robot.superstructure;

import frc.robot.subsystems.elevator.Elevator;
import frc.robot.superstructure.ElevatorContext.Request;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.StateMachine;
import org.wpilib.command3.StateMachine.State;

/** 上层流程的根图：长期存在，每次 OpMode.start 调一次 buildRootGraph 得到新的根图。 */
public final class Superstructure {
  /** 故障原因，日志与诊断用。 */
  private enum FaultReason {
    NONE,
    MECHANISM_DISCONNECT,
    RESET_TIMEOUT,
    MOTION_TIMEOUT
  }

  private final Elevator elevator;
  private final ElevatorContext context = new ElevatorContext();

  // 状态命令共用的运行状态，每个状态命令进入时重新开始。
  private String stateName = "IDLE";
  private boolean faulted;
  private FaultReason faultReason = FaultReason.NONE;
  // 这一步的目标（米）：电梯复位后才锁定，之前读数不可信。
  private double targetMeters;
  private boolean targetLocked;
  // 本周期的到位结果：电梯停在目标上并稳定。
  private boolean ready;

  public Superstructure(Elevator elevator) {
    this.elevator = elevator;
  }

  // ===== 请求：只记录，等待请求的状态读到后提交 =====

  /** 遥控绑定调用：请求只记录，等待请求的状态读到后交给动作状态。 */
  public void requestUpper() {
    context.requestUpper();
  }

  public void requestLower() {
    context.requestLower();
  }

  // ===== 根图 =====

  /** OpMode.start 调一次：清掉上一轮的请求，构造新的根图。 */
  public Command buildRootGraph() {
    StateMachine machine = new StateMachine("Superstructure");
    context.discardPending();
    faulted = false;
    faultReason = FaultReason.NONE;

    // 1. 状态：每个状态一个命令。
    State idle =
        machine.addState(waiting("IDLE", () -> elevator.isInitialized() && context.commit()));
    State moveToUpper =
        machine.addState(moving("MOVE_UPPER", SuperstructureConstants.UPPER_METERS));
    State moveToLower =
        machine.addState(moving("MOVE_LOWER", SuperstructureConstants.LOWER_METERS));
    State stopped = machine.addState(stopped());
    machine.setInitialState(idle);

    // 2. 故障转移：任何非停止状态检测到故障，都转入停止状态。
    // 全局转移先声明：同一周期内多条转移同时成立时，先声明的生效。
    machine.switchFromAny(idle, moveToUpper, moveToLower).to(stopped).when(() -> faulted);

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

    // 4. 根图：外层只等待状态机；根图整体被取消时电梯零输出。状态之间交接不停输出。
    return Command.noRequirements(coroutine -> coroutine.await(machine))
        .whenCanceled(elevator::handleDisabled)
        .named("SuperstructureRoot");
  }

  // ===== 状态命令的模板 =====

  /** 等待请求的状态：保持复位后锁定时的位置，不检查运动超时；completes 为真时结束。 */
  private Command waiting(String name, BooleanSupplier completes) {
    return stateCommand(name, completes, elevator::positionMeters, false);
  }

  /** 去某个高度的动作状态：检查运动超时，电梯停在目标上时结束。 */
  private Command moving(String name, double meters) {
    BooleanSupplier arrived =
        () -> {
          if (!ready) {
            return false;
          }
          context.finish();
          return true;
        };
    return stateCommand(name, arrived, () -> meters, true);
  }

  /**
   * 所有状态共用的命令：占用电梯，每周期按“测量 → 判断完成条件 → 写目标”运行。 目标在电梯复位完成后才锁定；checkTimeout
   * 为真时检查运动超时。检测到故障时停在当周期，根图随即转入停止状态。
   */
  private Command stateCommand(
      String name, BooleanSupplier completes, DoubleSupplier target, boolean checkTimeout) {
    return Command.requiring(elevator)
        .executing(
            coroutine -> {
              stateName = name;
              targetLocked = false;
              ready = false;
              while (true) {
                // 1. 测量：推进复位，检查故障，读到位结果。
                elevator.resetPosition();
                boolean fault = checkCommonFaults();
                if (!fault) {
                  lockTarget(target);
                  // 复位没完成时电梯算被限制：不算到位，也不累计可运动时间。
                  boolean held = !elevator.isInitialized();
                  ready = !held && elevator.atTarget(targetMeters);
                  elevator.tickMotion(held);
                  // 等待请求的状态保持位置，不是运动，不检查运动超时。
                  if (checkTimeout) {
                    fault = checkMotionTimeout();
                  }
                }

                if (fault) {
                  // 故障当周期已零输出；停在这里，根图随即转入停止状态。
                  coroutine.park();
                } else {
                  // 2. 判断完成条件。
                  boolean finished = completes.getAsBoolean();
                  // 3. 写目标。
                  if (targetLocked) {
                    elevator.applyGoal(targetMeters);
                  }
                  recordOutputs();
                  if (finished) {
                    return;
                  }
                  coroutine.yield();
                }
              }
            })
        .named("Superstructure/" + name);
  }

  /** 电梯复位完成后锁定这一步的目标，并让运动计时重新开始。 */
  private void lockTarget(DoubleSupplier target) {
    if (targetLocked || !elevator.isInitialized()) {
      return;
    }
    targetMeters = target.getAsDouble();
    targetLocked = true;
    elevator.startMotion();
  }

  /** 检查断连和复位超时；出现故障时零输出并返回 true。 */
  private boolean checkCommonFaults() {
    if (!elevator.connected()) {
      raiseFault(FaultReason.MECHANISM_DISCONNECT);
      return true;
    }
    if (elevator.isResetTimedOut()) {
      raiseFault(FaultReason.RESET_TIMEOUT);
      return true;
    }
    return false;
  }

  /** 检查运动超时：没有到位，并且可运动时间达到时限。出现故障时零输出并返回 true。 */
  private boolean checkMotionTimeout() {
    if (!elevator.motionTimedOut(targetMeters)) {
      return false;
    }
    raiseFault(FaultReason.MOTION_TIMEOUT);
    return true;
  }

  private void raiseFault(FaultReason reason) {
    faulted = true;
    faultReason = reason;
    elevator.handleDisabled();
    recordOutputs();
  }

  // 停止状态：电梯零输出。进入时清掉待处理的请求，等新的请求才回到等待状态。
  private Command stopped() {
    return Command.requiring(elevator)
        .executing(
            coroutine -> {
              stateName = "FAULT_LATCHED";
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

  // ===== 日志与观测 =====

  private void recordOutputs() {
    Logger.recordOutput("Superstructure/State", stateName);
    Logger.recordOutput("Superstructure/FaultReason", faultReason.name());
  }

  /** 当前状态的名称，测试与观测用。 */
  String stateName() {
    return stateName;
  }
}
