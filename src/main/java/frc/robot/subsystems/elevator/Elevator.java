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
  private final Debouncer gameSettled =
      new Debouncer(ElevatorConfig.GAME_SETTLE_SECONDS, Debouncer.DebounceType.RISING);
  private boolean ascending;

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
    this.settleDebouncer = new Debouncer(config.settleSeconds(), Debouncer.DebounceType.RISING);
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
    ascending = false;
    io.setStop();
  }

  // ===== 基础命令：上层流程用这三个命令组装状态 =====

  /** 去某个位置（米）：推进复位后下发目标，停在目标上并稳定后结束；断连、复位超时或运动超时时零输出并停下，等上层流程取消。 */
  public Command moveTo(double meters) {
    return run(coroutine -> {
          fault = Fault.NONE;
          startMotion();

          while (true) {
            // 1. 测量：推进复位，检查断连和复位超时。
            if (!advanceReset()) {
              coroutine.park();
            }

            if (!inputs.initialized) {
              // 复位没完成：位置读数不可信，不下发目标，也不累计可运动时间。
              movableTime.stop();
            } else {
              movableTime.start();

              // 2. 写目标。
              applyGoal(meters);

              // 3. 判断完成条件：到位就结束；一直没到位就是运动超时。
              if (atTarget(meters)) {
                motionComplete = true;
                return;
              }

              if (motionTimedOut(meters)) {
                raiseFault(Fault.MOTION_TIMEOUT);
                coroutine.park();
              }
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
          double target = 0.0;

          while (true) {
            if (!advanceReset()) {
              coroutine.park();
            }

            if (inputs.initialized) {
              if (!locked) {
                target = inputs.positionMeters;
                locked = true;
              }

              applyGoal(target);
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

  public boolean connected() {
    return inputs.connected;
  }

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
  public boolean stillAt(double meters) {
    return enabled.getAsBoolean()
        && inputs.initialized
        && faultReason() == Fault.NONE
        && withinTarget(meters);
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

  /** 三机构联动只在净空经过核对后调用。不会在未知高度时写入位置。 */
  public void home() {
    advanceReset();
  }

  public void startCoordinatedMove() {
    fault = Fault.NONE;
    startMotion();
    ascending = false;
    gameSettled.calculate(false);
  }

  public void follow(double requested, double allowed, boolean frozen) {
    ascending = false;
    if (!inputs.initialized || !isEnabled()) {
      handleDisabled();
      return;
    }
    if (!advanceReset()) {
      return;
    }
    boolean held = frozen || Math.abs(requested - allowed) > 1e-6;
    if (held) {
      movableTime.stop();
    } else {
      movableTime.start();
    }
    applyGoal(allowed);
    motionComplete = gameSettled.calculate(!held && atGameTarget(requested));
    if (motionComplete) {
      movableTime.reset();
    }
    if (!held && !atGameTarget(requested) && movableTime.hasElapsed(config.timeoutSeconds())) {
      raiseFault(Fault.MOTION_TIMEOUT);
      return;
    }
    ascending =
        !held
            && !motionComplete
            && targetMeters > inputs.positionMeters + ElevatorConfig.GAME_TOLERANCE_METERS;
  }

  public boolean ascending() {
    return ascending;
  }

  public boolean atGameTarget(double meters) {
    return inputs.initialized
        && inputs.connected
        && Math.abs(inputs.positionMeters - meters) < ElevatorConfig.GAME_TOLERANCE_METERS
        && Math.abs(inputs.velocityMps) < config.settleVelocityMps();
  }

  /** 进入一次运动时调用一次：可运动时间清零，稳定时间重新计算。 */
  private void startMotion() {
    motionComplete = false;
    movableTime.restart();

    // 送入一次“不在目标”，去抖器重新开始计稳定时间。
    settleDebouncer.calculate(false);
  }

  /** 写入本周期目标（米）：按行程限幅后交给 Motion Magic。 */
  private void applyGoal(double meters) {
    targetMeters = config.clampGoal(meters);
    io.setPositionMeters(targetMeters);
  }

  /** 是否停在指定位置：位置在容差内、速度低于稳定阈值，并保持一段时间。 */
  private boolean atTarget(double meters) {
    return settleDebouncer.calculate(withinTarget(meters));
  }

  /** 运动超时：没有停在指定位置，并且可运动时间达到时限。 */
  private boolean motionTimedOut(double meters) {
    return !withinTarget(meters) && movableTime.hasElapsed(config.timeoutSeconds());
  }

  private boolean withinTarget(double meters) {
    return Math.abs(inputs.positionMeters - meters) < config.toleranceMeters()
        && Math.abs(inputs.velocityMps) < config.settleVelocityMps();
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
