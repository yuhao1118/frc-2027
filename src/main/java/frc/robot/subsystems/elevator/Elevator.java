// 电梯唯一资源持有者：维护目标/状态/请求序号状态机，读输入、算电压、记录日志。
// 命令通过 addRequirements 获得资源；状态跨命令中断与重调度保留。控制不直接读 RobotState。
package frc.robot.subsystems.elevator;

import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.command2.SubsystemBase;

/** 电梯子系统：状态机 + 比例控制+重力补偿 电压控制，唯一电压出口受 enabled/connected 门控。 */
public final class Elevator extends SubsystemBase implements AutoCloseable {
  /** 电梯运行状态。 */
  public enum State {
    IDLE,
    MOVING,
    HOLDING,
    TIMEOUT
  }

  private final ElevatorIO io;
  private final ElevatorConfig config;
  private final DoubleSupplier clock;
  private final BooleanSupplier enabled;
  private final ElevatorIOInputsAutoLogged inputs = new ElevatorIOInputsAutoLogged();

  // 状态机字段：跨命令中断/重调度保留，命令 initialize 不重置这些值。
  private double goalMeters;
  private State state = State.IDLE;
  private double pendingGoal;
  private long requestSequence;
  private long lastProcessedSeq;
  private double movingSinceSec;
  private boolean resetPending = true;
  // 稳定保持计时：到点后需持续稳定 settleSeconds 才转 HOLDING。
  private double settleSinceSec = Double.NaN;
  // 本周期命令电压：日志直接记录命令值，避免读回快照滞后一周。
  private double commandedVolts;

  public Elevator(
      ElevatorIO io, ElevatorConfig config, DoubleSupplier clock, BooleanSupplier enabled) {
    this.io = io;
    this.config = config;
    this.clock = clock;
    this.enabled = enabled;
  }

  /** 写入新目标请求并自增序号；由 RequestElevatorGoal 在 teleopPermitted 为 true 时调用。 */
  public void requestGoal(double setpoint) {
    pendingGoal = config.clampGoal(setpoint);
    requestSequence++;
  }

  /** 禁用信号：置 reset 待消费并走零电压出口，即时记录零电压避免禁用首 tick 残留旧值。 */
  public void handleDisabled() {
    resetPending = true;
    setZeroVoltage();
    recordOutputs();
  }

  /** 读一次输入并记录；在 enabled 首周期、scheduler 之前消费 resetPending。 */
  public void readInputs() {
    io.updateInputs(inputs);
    Logger.processInputs("Elevator/Inputs", inputs);
    if (resetPending && enabled.getAsBoolean()) {
      // 首个 enabled 周期把 goal 重置为当前位置、清旧请求，之后新按键请求不被覆盖。
      goalMeters = inputs.positionMeters;
      pendingGoal = goalMeters;
      lastProcessedSeq = requestSequence;
      state = State.IDLE;
      settleSinceSec = Double.NaN;
      resetPending = false;
    }
    // 禁用时默认命令被取消，updateControl 不会被调用；这里补记禁用态输出，
    // 保证 /RealOutputs/Elevator/Volts 在禁用期间也连续反映零电压。
    if (!enabled.getAsBoolean()) {
      commandedVolts = 0.0;
      recordOutputs();
    }
  }

  /** 每周期由默认命令 execute 调用，算电压并输出；不重复消费 resetPending。 */
  public void updateControl() {
    double now = clock.getAsDouble();
    // 唯一电压出口门控：禁用或断连时强制零电压，覆盖任何 PID 输出。
    if (!enabled.getAsBoolean() || !inputs.connected) {
      setZeroVoltage();
      recordOutputs();
      return;
    }
    if (requestSequence != lastProcessedSeq) {
      // 采纳新请求：改 goal、转 MOVING、重置超时与稳定计时。
      goalMeters = pendingGoal;
      state = State.MOVING;
      movingSinceSec = now;
      settleSinceSec = Double.NaN;
      lastProcessedSeq = requestSequence;
    }
    double volts = computeVolts(now);
    commandedVolts = volts;
    io.setVoltage(volts);
    recordOutputs();
  }

  // 按状态机计算电压：IDLE/TIMEOUT 零电压，MOVING/HOLDING 用 kG+kP。
  // 穷尽枚举，不加 default 兜底——新增状态会编译报错而非静默归零。
  private double computeVolts(double now) {
    double error = goalMeters - inputs.positionMeters;
    return switch (state) {
      case IDLE -> 0.0;
      case MOVING -> {
        double volts = config.kG() + config.kP() * error;
        volts = clampVolts(volts);
        if (Math.abs(error) < config.toleranceMeters()
            && Math.abs(inputs.velocityMps) < config.settleVelocityMps()) {
          if (Double.isNaN(settleSinceSec)) {
            settleSinceSec = now;
          } else if (now - settleSinceSec >= config.settleSeconds()) {
            state = State.HOLDING;
          }
        } else {
          settleSinceSec = Double.NaN;
        }
        if (now - movingSinceSec > config.timeoutSeconds()) {
          state = State.TIMEOUT;
          yield 0.0;
        }
        yield volts;
      }
      case HOLDING -> clampVolts(config.kG() + config.kP() * error);
      case TIMEOUT -> 0.0;
    };
  }

  // 显式钳制电压到 [-12,12] 作边界保护；ElevatorSim 内部还会 clamp 到电池电压。
  private static double clampVolts(double volts) {
    return Math.clamp(volts, -12.0, 12.0);
  }

  private void setZeroVoltage() {
    commandedVolts = 0.0;
    io.setVoltage(0.0);
  }

  // 记录日志输出：AtGoal 反映"在有效控制态下实际到点且速度稳定"的观测，不拿状态历史当判据。
  // 禁用或断连时强制 false（自由下落不视为到点）；只在 MOVING/HOLDING 态且位置/速度满足判据时为 true。
  private void recordOutputs() {
    double error = goalMeters - inputs.positionMeters;
    boolean inControl = enabled.getAsBoolean() && inputs.connected;
    boolean atGoal =
        inControl
            && (state == State.MOVING || state == State.HOLDING)
            && Math.abs(error) < config.toleranceMeters()
            && Math.abs(inputs.velocityMps) < config.settleVelocityMps();
    Logger.recordOutput("Elevator/Goal", goalMeters);
    Logger.recordOutput("Elevator/Position", inputs.positionMeters);
    Logger.recordOutput("Elevator/Velocity", inputs.velocityMps);
    Logger.recordOutput("Elevator/Volts", commandedVolts);
    Logger.recordOutput("Elevator/AtGoal", atGoal);
    Logger.recordOutput("Elevator/RequestSequence", requestSequence);
    Logger.recordOutput("Elevator/State", state.name());
    // 仿真真值独立记录，供观测区分估计与物理。
    Logger.recordOutput("Simulation/Elevator/Position", inputs.positionMeters);
    Logger.recordOutput("Simulation/Elevator/Velocity", inputs.velocityMps);
  }

  public State state() {
    return state;
  }

  public double goalMeters() {
    return goalMeters;
  }

  public long requestSequence() {
    return requestSequence;
  }

  public double positionMeters() {
    return inputs.positionMeters;
  }

  public double velocityMps() {
    return inputs.velocityMps;
  }

  public double commandedVolts() {
    return commandedVolts;
  }

  /** 默认命令结束走与禁用同一的零电压出口。 */
  public void defaultEnded() {
    setZeroVoltage();
  }

  @Override
  public void close() {
    setZeroVoltage();
    io.close();
    CommandScheduler.getInstance().unregisterSubsystem(this);
  }
}
