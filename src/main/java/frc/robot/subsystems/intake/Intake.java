// 翻转机构按实测角运动，挡光和上一拍实际辊命令共同判断交接。
// 关节受限时暂停运动计时，退出和故障停轴、停辊，配电独立逐拍更新。
package frc.robot.subsystems.intake;

import frc.robot.robotstate.PowerState;
import frc.robot.subsystems.power.PowerManager.Load;
import java.util.List;
import java.util.function.BooleanSupplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.math.filter.Debouncer;
import org.wpilib.math.filter.Debouncer.DebounceType;
import org.wpilib.system.Timer;

/** intake 机构：pivot 位置目标输出 + roller/centering 电压控制 + hasCoral=!linebreak + isDownAndStable。 */
public final class Intake implements Mechanism, AutoCloseable {
  /** intake pivot 目标姿态，intakeAngle 向下正（0=Up 收起，126°=Down）。 */
  public enum PivotState {
    UP(0.0),
    DOWN(Math.toRadians(126.0)),
    TROUGH(Math.toRadians(25.639507));

    private final double angleRad;

    PivotState(double angleRad) {
      this.angleRad = angleRad;
    }

    public double angleRad() {
      return angleRad;
    }
  }

  /** intake roller 状态（rollerVolts, centeringVolts）。 */
  public enum RollerState {
    IN(-6.0, -8.0),
    TROUGH_OUT(3.25, 0.0),
    OUT(8.0, 0.0),
    OFF(0.0, 0.0);

    private final double rollerVolts;
    private final double centeringVolts;

    RollerState(double rollerVolts, double centeringVolts) {
      this.rollerVolts = rollerVolts;
      this.centeringVolts = centeringVolts;
    }

    public double rollerVolts() {
      return rollerVolts;
    }

    public double centeringVolts() {
      return centeringVolts;
    }

    /** 是否在实际送料（In/Out/TroughOut），用于物料超时与 ObservationValid。Off 不计。 */
    public boolean isFeeding() {
      return this != OFF;
    }

    /** 是否在吐料（Out/TroughOut），用于清空确认。 */
    public boolean isScoring() {
      return this == OUT || this == TROUGH_OUT;
    }
  }

  private final IntakeIO io;
  private final IntakeConfig config;
  private final BooleanSupplier enabled;
  private final PowerState powerState;
  private final IntakeIOInputsAutoLogged inputs = new IntakeIOInputsAutoLogged();
  private final Timer moving = new Timer();
  private final Timer feeding = new Timer();
  private final Debouncer settled;
  private RollerState roller = RollerState.OFF;
  private boolean ready;
  private boolean timedOut;
  private double target = Double.NaN;

  public Intake(IntakeIO io, IntakeConfig config, BooleanSupplier enabled, PowerState powerState) {
    this.io = io;
    this.config = config;
    this.enabled = enabled;
    this.powerState = powerState;
    settled = new Debouncer(config.settleSeconds(), DebounceType.RISING);
  }

  public void readInputs() {
    io.updateInputs(inputs);
    Logger.processInputs("Intake/Inputs", inputs);
    Logger.recordOutput("Intake/HasCoral", hasCoral());

    if (observationValid() && !pieceCleared()) {
      feeding.start();
    } else {
      resetFeedTimer();
    }
  }

  public void resetFeedTimer() {
    feeding.stop();
    feeding.reset();
  }

  public boolean feedTimedOut() {
    return feeding.hasElapsed(config.feedTimeoutSeconds());
  }

  public boolean observationValid() {
    return inputs.connected && roller.isFeeding();
  }

  public boolean connected() {
    return inputs.connected;
  }

  public double positionRad() {
    return inputs.positionRad;
  }

  public double rollerAngleRad() {
    return inputs.rollerAngleRad;
  }

  public RollerState lastRoller() {
    return roller;
  }

  public double centeringAngleRad() {
    return inputs.centeringAngleRad;
  }

  public boolean hasCoral() {
    return !inputs.linebreak;
  }

  public boolean hasPiece() {
    return observationValid() && hasCoral();
  }

  public boolean pieceCleared() {
    return observationValid() && roller.isScoring() && !hasCoral();
  }

  public boolean isDownAndStable() {
    return at(PivotState.DOWN.angleRad());
  }

  /** 只在原始目标改变或进入新动作时重启，净空限制变化不延长超时。 */
  public void startMotion() {
    ready = false;
    timedOut = false;
    moving.restart();
    settled.calculate(false);
    target = Double.NaN;
  }

  public boolean at(double rad) {
    return Math.abs(rad - inputs.positionRad) < config.toleranceRad()
        && Math.abs(inputs.velocityRadS) < config.settleVelocityRadS();
  }

  public boolean ready() {
    return ready;
  }

  public boolean motionTimedOut() {
    return timedOut;
  }

  /** 由占用三机构的联动命令调用。以原目标判到位，写入净空允许的角度。 */
  public void follow(double requested, double allowed, RollerState demand, boolean frozen) {
    if (!enabled.getAsBoolean() || !inputs.connected) {
      handleDisabled();
      return;
    }
    if (target != requested) {
      startMotion();
      target = requested;
    }
    boolean held = frozen || Math.abs(requested - allowed) > 1e-6;
    if (held) {
      moving.stop();
    } else {
      moving.start();
    }
    ready = settled.calculate(!held && at(requested));
    // 已稳定后若再次受扰，留出完整的回位时间。
    if (ready) {
      moving.reset();
    }
    timedOut = !held && !at(requested) && moving.hasElapsed(config.timeoutSeconds());
    if (timedOut) {
      handleDisabled();
      return;
    }
    double radians = Math.clamp(allowed, config.minRad(), config.maxRad());
    io.setPivotPositionRad(radians);
    roller = demand;
    if (frozen) {
      roller = RollerState.OFF;
    }
    io.setRollerVoltage(roller.rollerVolts());
    io.setCenteringVoltage(roller.centeringVolts());
    record(radians);
  }

  public Command stop() {
    return runRepeatedly(this::handleDisabled).named("Intake/Stop");
  }

  public void handleDisabled() {
    ready = false;
    roller = RollerState.OFF;
    io.setPivotStop();
    io.setRollerStop();
    resetFeedTimer();

    record(Double.NaN);
  }

  private void record(double radians) {
    Logger.recordOutput("Intake/PivotEffectiveRad", radians);
    Logger.recordOutput("Intake/RollerRequested", roller.name());
  }

  public Load powerUsage() {
    var load = Load.from(inputs.supplyCurrentAmps, inputs.supplyValid, 0, 3);
    Logger.recordOutput("Intake/Power/SupplyAmps", load.amps());
    return load;
  }

  public List<String> limitReadIssues() {
    return inputs.limitReadIssues("INTAKE", List.of("PIVOT", "ROLLER", "CENTERING"));
  }

  public void writeOutputs() {
    io.setSupplyLimits(config.supplyLimit(powerState.getProfile()));
  }

  @Override
  public void close() {
    handleDisabled();
    io.close();
  }
}
