// 电梯机构：资源身份加基础命令。位置闭环由 TalonFX 完成，这里只下发目标、读输入和记录日志。
// 机构提供去某个位置、保持、停止三个基础命令；复位、到位、超时和故障的判断都写在这里，上层流程只组装这些命令。
package frc.robot.subsystems.elevator;

import frc.robot.robotstate.PowerState;
import frc.robot.subsystems.power.PowerManager.Load;
import java.util.List;
import java.util.function.BooleanSupplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.math.filter.Debouncer;
import org.wpilib.system.Timer;

/** 电梯机构：提供去某个位置、保持、停止三个基础命令，以及位置和故障状态的查询。 */
public final class Elevator implements Mechanism, AutoCloseable {
  /** 故障原因：供请求资格和整车诊断读取。 */
  public enum Fault {
    NONE,
    DISCONNECTED,
    RESET_TIMEOUT,
    MOTION_TIMEOUT
  }

  private static final List<String> MOTOR_NAMES = List.of("LEADER", "FOLLOWER");

  private final ElevatorIO io;
  private final ElevatorConfig config;
  private final PowerState powerState;
  private final BooleanSupplier enabled;

  private final ElevatorIOInputsAutoLogged inputs = new ElevatorIOInputsAutoLogged();

  // 到位判断用的上升沿去抖：停在目标上满稳定时间才算到位。
  private final Debouncer settleDebouncer;

  // 进入这次运动以来的可运动时间：复位没完成时暂停计时。
  private final Timer movableTime = new Timer();

  // 当前目标（米）：基础命令每周期写入。
  private double targetMeters;

  // 当前故障：去某个位置、保持这两个命令开始时清除，检测到故障时记下原因；停止命令不清除。
  private Fault fault = Fault.NONE;
  private boolean motionComplete;

  public Elevator(ElevatorIO io, ElevatorConfig config, BooleanSupplier enabled) {
    this(io, config, enabled, new PowerState());
  }

  public Elevator(
      ElevatorIO io, ElevatorConfig config, BooleanSupplier enabled, PowerState powerState) {
    this.powerState = powerState;
    this.io = io;
    this.config = config;
    this.enabled = enabled;
    this.settleDebouncer =
        new Debouncer(config.arrival().settleSeconds(), Debouncer.DebounceType.RISING);
  }

  public boolean isEnabled() {
    return enabled.getAsBoolean();
  }

  /** 只供驾驶端诊断，不参与运动命令的故障判定。 */
  public List<String> limitReadIssues() {
    return inputs.limitReadIssues("ELEVATOR", MOTOR_NAMES);
  }

  public Load powerUsage() {
    var load = Load.from(inputs.supplyCurrentAmps, inputs.supplyValid, 0, 2);
    Logger.recordOutput("Elevator/Power/SupplyAmps", load.amps());
    return load;
  }

  public void writeOutputs() {
    var cap = config.supplyLimit(powerState.getProfile());
    Logger.recordOutput("Elevator/Power/CapAmps", cap.orElse(0));
    io.setSupplyLimits(cap);
  }

  /** 读一次输入并记录；禁用期间同样执行，日志保持连续。 */
  public void readInputs() {
    io.updateInputs(inputs);
    Logger.processInputs("Elevator/Inputs", inputs);
    recordOutputs();
  }

  /** 模式切到禁用时调用：停止输出。 */
  public void handleDisabled() {
    io.setStop();
  }

  // ===== 基础命令：上层流程用这三个命令组装状态 =====

  /** 去某个位置（米）：推进复位后下发目标，停在目标上并稳定后结束；断连、复位超时或运动超时时零输出并停下，等上层流程取消。 */
  public Command moveTo(double goalMeters) {
    return run(coroutine -> {
          fault = Fault.NONE;
          motionComplete = false;
          movableTime.restart();
          // 新动作从未到位开始，不能继承上一次的稳定时间。
          settleDebouncer.calculate(false);

          while (true) {
            if (!advanceReset()) {
              coroutine.park();
            }
            if (!inputs.initialized) {
              // 复位完成前不下发目标，也不累计可运动时间。
              movableTime.stop();
              coroutine.yield();
              continue;
            }

            movableTime.start();
            applyGoal(goalMeters);

            // 按原始目标判断到位，每拍只推进一次稳定计时。
            boolean withinTolerance = withinTarget(goalMeters);
            if (settleDebouncer.calculate(withinTolerance)) {
              motionComplete = true;
              return;
            }
            if (!withinTolerance && movableTime.hasElapsed(config.arrival().timeoutSeconds())) {
              raiseFault(Fault.MOTION_TIMEOUT);
              coroutine.park();
            }
            coroutine.yield();
          }
        })
        .named("Elevator/MoveTo");
  }

  /** 保持当前位置：推进复位后把目标锁定为当时的位置并一直保持；断连或复位超时时零输出并停下，等上层流程取消。 */
  public Command hold() {
    return run(coroutine -> {
          fault = Fault.NONE;

          // 目标在复位完成时锁定为当时的位置；锁定之前不下发。
          boolean locked = false;
          double holdHeightMeters = 0.0;

          while (true) {
            if (!advanceReset()) {
              coroutine.park();
            }

            if (inputs.initialized) {
              if (!locked) {
                holdHeightMeters = inputs.positionMeters;
                locked = true;
              }

              applyGoal(holdHeightMeters);
            }

            coroutine.yield();
          }
        })
        .named("Elevator/Hold");
  }

  /** 停止：零输出并一直保持，直到被取消。 */
  public Command stop() {
    return runRepeatedly(this::handleDisabled).named("Elevator/Stop");
  }

  // ===== 状态的查询 =====

  /** 位置读数（米）。 */
  public double positionMeters() {
    return inputs.positionMeters;
  }

  /** 位置读数是否可信：上电复位已经完成。 */
  public boolean isInitialized() {
    return inputs.initialized;
  }

  /** 是否处于故障：基础命令检测到断连、复位超时或运动超时，已经零输出并停下。 */
  public boolean inFault() {
    return fault != Fault.NONE;
  }

  /** 最近一次位置命令是否已稳定完成。读取不会推进去抖器。 */
  public boolean motionComplete() {
    return motionComplete;
  }

  /** 用同一份输入判断申请动作的资格，复位等待单独报告。 */
  public Fault faultReason() {
    if (!inputs.connected) {
      return Fault.DISCONNECTED;
    }
    if (inputs.resetTimedOut) {
      return Fault.RESET_TIMEOUT;
    }

    return fault;
  }

  /** 按请求的原始目标复核，避免把后续 hold 的锁定位置当成原来的目标。 */
  public boolean stillAt(double goalMeters) {
    return enabled.getAsBoolean()
        && inputs.initialized
        && faultReason() == Fault.NONE
        && withinTarget(goalMeters);
  }

  // ===== 基础命令共用的每周期步骤 =====

  /** 每个周期调用一次：推进复位，再检查断连和复位超时。出现故障时零输出并返回 false。 */
  private boolean advanceReset() {
    if (!inputs.initialized) {
      io.reset();
    }

    if (!inputs.connected) {
      raiseFault(Fault.DISCONNECTED);
      return false;
    }

    if (inputs.resetTimedOut) {
      raiseFault(Fault.RESET_TIMEOUT);
      return false;
    }

    return true;
  }

  /** 写入本周期目标（米）：按行程限幅后交给 Motion Magic。 */
  private void applyGoal(double goalMeters) {
    var mechanics = config.mechanics();
    targetMeters = Math.clamp(goalMeters, mechanics.minMeters(), mechanics.maxMeters());
    io.setPositionMeters(targetMeters);
  }

  private boolean withinTarget(double goalMeters) {
    var arrival = config.arrival();
    return Math.abs(inputs.positionMeters - goalMeters) < arrival.toleranceMeters()
        && Math.abs(inputs.velocityMps) < arrival.settleVelocityMps();
  }

  /** 记下故障原因并零输出。 */
  private void raiseFault(Fault reason) {
    fault = reason;
    io.setStop();
    Logger.recordOutput("Elevator/FaultReason", reason.name());
  }

  private void recordOutputs() {
    boolean atGoal = enabled.getAsBoolean() && inputs.connected && withinTarget(targetMeters);
    Logger.recordOutput("Elevator/Goal", targetMeters);
    Logger.recordOutput("Elevator/Position", inputs.positionMeters);
    Logger.recordOutput("Elevator/Velocity", inputs.velocityMps);
    Logger.recordOutput("Elevator/Volts", inputs.appliedVolts);
    Logger.recordOutput("Elevator/AtGoal", atGoal);
    Logger.recordOutput("Elevator/Initialized", inputs.initialized);
    Logger.recordOutput("Elevator/FaultReason", fault.name());

    // 仿真真值独立记录，供观测区分估计与物理。
    Logger.recordOutput("Simulation/Elevator/Position", inputs.positionMeters);
    Logger.recordOutput("Simulation/Elevator/Velocity", inputs.velocityMps);
  }

  @Override
  public void close() {
    io.setStop();
    io.close();
  }
}
