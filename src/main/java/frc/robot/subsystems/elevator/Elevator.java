// 电梯机构：资源身份加目标写入。位置闭环由 TalonFX 完成，这里只下发目标、读输入和记录日志。
// 上层流程每周期写入位置目标、推进复位，并查询是否到位、是否运动超时、是否已复位；流程状态在根图里。
package frc.robot.subsystems.elevator;

import java.util.function.BooleanSupplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Mechanism;
import org.wpilib.math.filter.Debouncer;
import org.wpilib.system.Timer;

/** 电梯机构：上层流程每周期写入位置目标，并查询到位与运动超时。 */
public final class Elevator implements Mechanism, AutoCloseable {
  private final ElevatorIO io;
  private final ElevatorConfig config;
  private final BooleanSupplier enabled;
  private final ElevatorIOInputsAutoLogged inputs = new ElevatorIOInputsAutoLogged();
  // 到位判断用的上升沿去抖：停在目标上满稳定时间才算到位。
  private final Debouncer settleDebouncer;
  // 进入这一步以来的可运动时间：被限制住时暂停计时。
  private final Timer movableTime = new Timer();

  // 当前目标（米）：上层流程每周期写入，重新使能后先重置为当前位置。
  private double targetMeters;
  // 待处理的目标复位：首个使能周期把目标重置为当前位置。
  private boolean resetPending = true;

  public Elevator(ElevatorIO io, ElevatorConfig config, BooleanSupplier enabled) {
    this.io = io;
    this.config = config;
    this.enabled = enabled;
    this.settleDebouncer = new Debouncer(config.settleSeconds(), Debouncer.DebounceType.RISING);
  }

  /** 读一次输入并记录；禁用期间同样执行，日志保持连续。 */
  public void readInputs() {
    io.updateInputs(inputs);
    Logger.processInputs("Elevator/Inputs", inputs);
    if (resetPending && enabled.getAsBoolean()) {
      // 首个使能周期把目标重置为当前位置，禁用前的目标不再有效。
      targetMeters = inputs.positionMeters;
      resetPending = false;
    }
    recordOutputs();
  }

  /** 模式切到禁用时调用：停止输出，下次使能时目标回到当前位置。 */
  public void handleDisabled() {
    resetPending = true;
    io.setStop();
  }

  /** 写入本周期目标（米）：按行程限幅后交给 Motion Magic。还没复位时位置读数不可信，不下发目标。 */
  public void applyGoal(double meters) {
    targetMeters = config.clampGoal(meters);
    if (!inputs.initialized) {
      return;
    }
    io.setPositionMeters(targetMeters);
  }

  // ===== 复位 =====

  /** 每个周期调用一次：还没复位时调用 IO 的复位，已复位后不做任何事。 */
  public void resetPosition() {
    if (!inputs.initialized) {
      io.reset();
    }
  }

  /** 位置读数是否可信。 */
  public boolean isInitialized() {
    return inputs.initialized;
  }

  /** 复位是否超时。 */
  public boolean isResetTimedOut() {
    return inputs.resetTimedOut;
  }

  // ===== 上层流程的查询：到位与运动超时 =====

  /** 进入新的一步时调用一次：可运动时间清零，稳定时间重新计算。 */
  public void startMotion() {
    movableTime.restart();
    // 送入一次“不在目标”，去抖器重新开始计稳定时间。
    settleDebouncer.calculate(false);
  }

  /** 是否停在指定位置：位置在容差内、速度低于稳定阈值，并保持一段时间。 */
  public boolean atTarget(double meters) {
    return settleDebouncer.calculate(withinTarget(meters));
  }

  /** 每周期调用一次：被限制住时暂停计时，不累计可运动时间。 */
  public void tickMotion(boolean held) {
    if (held) {
      movableTime.stop();
    } else {
      movableTime.start();
    }
  }

  /** 运动超时：没有停在指定位置，并且可运动时间达到时限。 */
  public boolean motionTimedOut(double meters) {
    return !withinTarget(meters) && movableTime.hasElapsed(config.timeoutSeconds());
  }

  private boolean withinTarget(double meters) {
    return Math.abs(inputs.positionMeters - meters) < config.toleranceMeters()
        && Math.abs(inputs.velocityMps) < config.settleVelocityMps();
  }

  private void recordOutputs() {
    boolean atGoal = enabled.getAsBoolean() && inputs.connected && withinTolerance();
    Logger.recordOutput("Elevator/Goal", targetMeters);
    Logger.recordOutput("Elevator/Position", inputs.positionMeters);
    Logger.recordOutput("Elevator/Velocity", inputs.velocityMps);
    Logger.recordOutput("Elevator/Volts", inputs.appliedVolts);
    Logger.recordOutput("Elevator/AtGoal", atGoal);
    Logger.recordOutput("Elevator/Initialized", inputs.initialized);
    // 仿真真值独立记录，供观测区分估计与物理。
    Logger.recordOutput("Simulation/Elevator/Position", inputs.positionMeters);
    Logger.recordOutput("Simulation/Elevator/Velocity", inputs.velocityMps);
  }

  private boolean withinTolerance() {
    return Math.abs(targetMeters - inputs.positionMeters) < config.toleranceMeters()
        && Math.abs(inputs.velocityMps) < config.settleVelocityMps();
  }

  public double positionMeters() {
    return inputs.positionMeters;
  }

  public boolean connected() {
    return inputs.connected;
  }

  @Override
  public void close() {
    io.setStop();
    io.close();
  }
}
