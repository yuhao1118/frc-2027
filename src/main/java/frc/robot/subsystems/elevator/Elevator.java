// 电梯机构：资源身份加基础动作工厂。位置闭环由 TalonFX 完成，这里只下发目标、读输入和记录日志。
// 流程状态在 superstructure 的根图里；机构只保存当前目标和到位判据，Java 里没有电压计算。
package frc.robot.subsystems.elevator;

import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;

/** 电梯机构：提供 moveTo、stop 基础动作；到位判据和日志在这里。 */
public final class Elevator implements Mechanism, AutoCloseable {
  private final ElevatorIO io;
  private final ElevatorConfig config;
  private final DoubleSupplier clock;
  private final BooleanSupplier enabled;
  private final ElevatorIOInputsAutoLogged inputs = new ElevatorIOInputsAutoLogged();

  // 当前目标（米）：moveTo 写入，每次重新使能时重置为当前位置。
  private double targetMeters;
  // 稳定保持计时：到位判据持续为真满 settleSeconds 才算稳定。
  private double settledSinceSec = Double.NaN;
  // 待处理的目标复位：首个使能周期把目标重置为当前位置。
  private boolean resetPending = true;

  public Elevator(
      ElevatorIO io, ElevatorConfig config, DoubleSupplier clock, BooleanSupplier enabled) {
    this.io = io;
    this.config = config;
    this.clock = clock;
    this.enabled = enabled;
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

  /** 到达目标并保持：下发位置闭环目标，等到稳定在目标附近或超时；被取消时停止输出。 */
  public Command moveTo(double meters) {
    return run(coroutine -> {
          targetMeters = config.clampGoal(meters);
          io.setPositionMeters(targetMeters);
          double startedSec = clock.getAsDouble();
          while (!atGoal() && clock.getAsDouble() - startedSec < config.timeoutSeconds()) {
            coroutine.yield();
          }
        })
        .whenCanceled(io::setStop)
        .named("elevator/moveTo");
  }

  /** 停止：下发零输出并保持，直到被取消。 */
  public Command stop() {
    return run(coroutine -> {
          io.setStop();
          coroutine.park();
        })
        .named("elevator/stop");
  }

  /** 到位：位置与速度都在容差内，并持续稳定了 settleSeconds。 */
  public boolean atGoal() {
    if (!withinTolerance()) {
      settledSinceSec = Double.NaN;
      return false;
    }
    if (Double.isNaN(settledSinceSec)) {
      settledSinceSec = clock.getAsDouble();
      return false;
    }
    return clock.getAsDouble() - settledSinceSec >= config.settleSeconds();
  }

  private boolean withinTolerance() {
    return Math.abs(targetMeters - inputs.positionMeters) < config.toleranceMeters()
        && Math.abs(inputs.velocityMps) < config.settleVelocityMps();
  }

  // AtGoal 只看有效控制下的实际位置：禁用或断连时为 false，自由下落不算到点。
  private void recordOutputs() {
    boolean atGoal = enabled.getAsBoolean() && inputs.connected && withinTolerance();
    Logger.recordOutput("Elevator/Goal", targetMeters);
    Logger.recordOutput("Elevator/Position", inputs.positionMeters);
    Logger.recordOutput("Elevator/Velocity", inputs.velocityMps);
    Logger.recordOutput("Elevator/Volts", inputs.appliedVolts);
    Logger.recordOutput("Elevator/AtGoal", atGoal);
    // 仿真真值独立记录，供观测区分估计与物理。
    Logger.recordOutput("Simulation/Elevator/Position", inputs.positionMeters);
    Logger.recordOutput("Simulation/Elevator/Velocity", inputs.velocityMps);
  }

  public double goalMeters() {
    return targetMeters;
  }

  public double positionMeters() {
    return inputs.positionMeters;
  }

  @Override
  public void close() {
    io.setStop();
    io.close();
  }
}
