// 手臂按实测角和限位目标运动，持料与清空只认滚轮电流。
// 关节受限时暂停运动计时，退出和故障停轴、停辊，配电独立逐拍更新。
package frc.robot.subsystems.arm;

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

/** 手臂机构：pivot 位置目标输出 + roller duty 控制 + 双向电流去抖。 */
public final class Arm implements Mechanism, AutoCloseable {
  /** arm pivot 目标姿态，rawAngleRad 为 RIGHT 侧正约定，mirrored=true 时 LEFT 侧取负镜像。 */
  public enum PivotState {
    UP(Math.PI, false),
    ALGAE_UP(Math.PI, false),
    DOWN(0.0, false),
    SCORE_CORAL(Math.toRadians(130.0), true),
    FINISH_SCORE_CORAL(Math.toRadians(105.0), true),
    ABOVE_SCORE_CORAL(Math.toRadians(160.0), true),
    L4_SCORE_CORAL(Math.toRadians(135.0), true),
    L4_FINISH_SCORE_CORAL(Math.toRadians(100.0), true),
    GET_ALGAE(Math.toRadians(100.0), true),
    POST_ALGAE(Math.toRadians(110.0), true),
    DESCORE_ALGAE(Math.toRadians(110.0), true),
    SAFE_INSIDE_ROBOT_ANGLE(Math.toRadians(140.0), true),
    PRE_BARGE(Math.toRadians(160.0), true),
    BARGE_SCORE(Math.toRadians(160.0), true),
    PROCESSOR(Math.toRadians(70.0), true),
    ALGAE_GROUND_PICKUP(Math.toRadians(-78.0), false),
    EXIT_ALGAE_GROUND_PICKUP(Math.toRadians(-95.0), false);

    private final double rawAngleRad;
    private final boolean mirrored;

    PivotState(double rawAngleRad, boolean mirrored) {
      this.rawAngleRad = rawAngleRad;
      this.mirrored = mirrored;
    }

    /** 按 side 返回目标角度（RIGHT=正原值，LEFT=负镜像）。固定角度（如地面 -78°）不镜像。 */
    public double angleFor(Side side) {
      if (mirrored && side == Side.LEFT) {
        return -rawAngleRad;
      }
      return rawAngleRad;
    }
  }

  /** roller duty cycle（×12V ref=电压）。 */
  public enum RollerState {
    OFF(0.0),
    SLOW_IDLE(-0.035),
    IDLE(-0.035),
    ALGAE_IDLE(-0.225),
    IN(-1.0),
    SLOW_OUT(0.075),
    OUT(1.0),
    DESCORE(0.8);

    private final double dutyCycle;

    RollerState(double dutyCycle) {
      this.dutyCycle = dutyCycle;
    }

    public double dutyCycle() {
      return dutyCycle;
    }

    /** Idle/SlowIdle 用低阈值，其余用高阈值。 */
    public boolean usesIdleThreshold() {
      return this == IDLE || this == SLOW_IDLE;
    }

    /** 是否在吐料（Out/SlowOut），用于清空确认。Descore 是持续清障，不按吐料清空确认。 */
    public boolean isScoring() {
      return this == OUT || this == SLOW_OUT;
    }

    /** 是否在实际送料（In/Out/SlowOut），用于物料超时与 ObservationValid。Descore 是清障动作，不计送料超时。 */
    public boolean isFeeding() {
      return this == IN || this == OUT || this == SLOW_OUT;
    }
  }

  /** arm 侧别。 */
  public enum Side {
    LEFT,
    RIGHT
  }

  private final ArmIO io;
  private final ArmConfig config;
  private final BooleanSupplier enabled;
  private final PowerState powerState;
  private final ArmIOInputsAutoLogged inputs = new ArmIOInputsAutoLogged();
  private final Timer moving = new Timer();
  private final Timer feeding = new Timer();
  private final Debouncer settled;
  private RollerState roller = RollerState.OFF;
  private boolean ready;
  private boolean timedOut;
  private double target = Double.NaN;

  private final Debouncer coral;
  private final Debouncer algae;
  private final Timer clearing = new Timer();
  private boolean hasObject;

  public Arm(ArmIO io, ArmConfig config, BooleanSupplier enabled, PowerState powerState) {
    this.io = io;
    this.config = config;
    this.enabled = enabled;
    this.powerState = powerState;
    settled = new Debouncer(config.settleSeconds(), DebounceType.RISING);
    coral = new Debouncer(config.coralDebounceSeconds(), DebounceType.BOTH);
    algae = new Debouncer(config.algaeDebounceSeconds(), DebounceType.BOTH);
  }

  public void readInputs() {
    io.updateInputs(inputs);
    Logger.processInputs("Arm/Inputs", inputs);

    double threshold = config.activeCurrentThresholdAmps();
    if (roller.usesIdleThreshold()) {
      threshold = config.idleCurrentThresholdAmps();
    }
    boolean blocked = inputs.connected && inputs.rollerStatorCurrentAmps > threshold;
    boolean coralDetected = coral.calculate(blocked);
    boolean algaeDetected = algae.calculate(blocked);
    hasObject = coralDetected;
    if (roller == RollerState.ALGAE_IDLE) {
      hasObject = algaeDetected;
    }
    if (observationValid()
        && roller.isScoring()
        && inputs.rollerStatorCurrentAmps < config.clearingCurrentThresholdAmps()) {
      clearing.start();
    } else {
      clearing.stop();
      clearing.reset();
    }
    Logger.recordOutput("Arm/HasObject", hasObject);
    Logger.recordOutput(
        "Arm/BeyondCableEstimate", Math.abs(inputs.positionRad) > Math.toRadians(290));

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

  public boolean initialized() {
    return inputs.initialized;
  }

  public boolean hasObject() {
    return hasObject;
  }

  public boolean hasPiece() {
    return observationValid() && hasObject;
  }

  public boolean pieceCleared() {
    return observationValid()
        && roller.isScoring()
        && !hasObject
        && inputs.rollerStatorCurrentAmps < config.jamCurrentThresholdAmps()
        && clearing.hasElapsed(config.clearingSeconds());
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
        && Math.abs(inputs.velocityRadS) < config.stableVelocityRadS();
  }

  public boolean ready() {
    return ready;
  }

  public boolean motionTimedOut() {
    return timedOut;
  }

  /** 由占用三机构的联动命令调用。以原目标判到位，写入净空允许的角度。 */
  public void followPivot(double requested, double allowed, boolean frozen) {
    if (!enabled.getAsBoolean() || !inputs.connected || !inputs.initialized) {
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
    double radians = Math.clamp(allowed, ArmConfig.MIN_RAD, ArmConfig.MAX_RAD);
    io.setPivotPositionRad(radians);
    Logger.recordOutput("Arm/PivotEffectiveRad", radians);
  }

  /** 出料取决于本拍三机构是否都到位，在联动计算结束后下发。 */
  public void runRoller(RollerState demand) {
    if (!enabled.getAsBoolean() || !inputs.connected || !inputs.initialized || timedOut) {
      handleDisabled();
      return;
    }
    roller = demand;
    io.setRollerDutyCycle(roller.dutyCycle());
    Logger.recordOutput("Arm/RollerRequested", roller.name());
  }

  public Command stop() {
    return runRepeatedly(this::handleDisabled).named("Arm/Stop");
  }

  public void handleDisabled() {
    ready = false;
    roller = RollerState.OFF;
    io.setPivotStop();
    io.setRollerStop();
    resetFeedTimer();
    clearing.stop();
    clearing.reset();

    Logger.recordOutput("Arm/PivotEffectiveRad", Double.NaN);
    Logger.recordOutput("Arm/RollerRequested", roller.name());
  }

  public Load powerUsage() {
    var load = Load.from(inputs.supplyCurrentAmps, inputs.supplyValid, 0, 2);
    Logger.recordOutput("Arm/Power/SupplyAmps", load.amps());
    return load;
  }

  public List<String> limitReadIssues() {
    return inputs.limitReadIssues("ARM", List.of("PIVOT", "ROLLER"));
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
