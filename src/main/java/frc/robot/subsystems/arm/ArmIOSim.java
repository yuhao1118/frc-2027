// 手臂仿真 IO：继承 ArmIOPhoenix 复用配置/请求/信号读取。
// pivot 桥接 TalonFXSimState 与 SingleJointedArmSim（q=θ-π/2），roller 桥接 DCMotorSim。
// rollerBlocked 布尔让结构模型执行阻挡约束，Phoenix 计算电流。CANcoderSimState 连续回填。
package frc.robot.subsystems.arm;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.sim.CANcoderSimState;
import com.ctre.phoenix6.sim.ChassisReference;
import com.ctre.phoenix6.sim.TalonFXSimState;
import frc.robot.Constants;
import org.wpilib.hardware.hal.SimBoolean;
import org.wpilib.hardware.hal.SimDevice;
import org.wpilib.hardware.hal.SimDevice.Direction;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.system.Models;
import org.wpilib.simulation.DCMotorSim;
import org.wpilib.simulation.SingleJointedArmSim;

/** 仿真手臂 IO：pivot + roller 桥接官方 SimState 与 WPILib 物理模型。 */
public final class ArmIOSim extends ArmIOPhoenix {
  // q=θ-π/2：θ 从下 0 起算，q 0=水平；min/max 各减 π/2。
  private static final double Q_OFFSET = Math.PI / 2.0;

  private final SingleJointedArmSim pivotSim;
  private final DCMotorSim rollerSim;
  // pivot Orientation=CW（机械安装与 Inverted=Clockwise_Positive 一致）。
  private final TalonFXSimState pivotSimState;
  // roller Orientation=CCW（默认）。
  private final TalonFXSimState rollerSimState;
  private final CANcoderSimState encoderSimState;
  // rollerBlocked：结构模型执行阻挡约束，Phoenix 计算电流。
  private final SimDevice rollerBlockedDevice;
  private final SimBoolean rollerBlocked;
  // 本周期回填的初始 encoderRaw（calibrationSignalReady 比对用）。
  private double initEncoderRaw = Double.NaN;

  public ArmIOSim(ArmConfig config) {
    super(config);
    pivotSimState = pivotMotor.getSimState();
    pivotSimState.Orientation = ChassisReference.Clockwise_Positive;
    rollerSimState = rollerMotor.getSimState();
    rollerSimState.Orientation = ChassisReference.CounterClockwise_Positive;
    encoderSimState = absoluteEncoder.getSimState();
    encoderSimState.Orientation = ChassisReference.CounterClockwise_Positive;
    pivotSimState.setMotorType(TalonFXSimState.MotorType.KrakenX60);
    rollerSimState.setMotorType(TalonFXSimState.MotorType.KrakenX60);

    DCMotor motor = DCMotor.getKrakenX60Foc(1);
    pivotSim =
        new SingleJointedArmSim(
            motor,
            config.gearing(),
            config.jKgM2(),
            config.armLengthMeters(),
            config.minRad() - Q_OFFSET,
            config.maxRad() - Q_OFFSET,
            true,
            Math.PI / 2.0); // startAngle: q=π/2 → θ=π 竖直向上
    var rollerModel =
        Models.singleJointedArmFromPhysicalConstants(
            motor, config.rollerJKgM2(), config.rollerReduction());
    rollerSim = new DCMotorSim(rollerModel, motor);
    rollerBlockedDevice = SimDevice.create("sim:arm:rollerBlocked");
    rollerBlocked =
        rollerBlockedDevice != null
            ? rollerBlockedDevice.createBoolean("blocked", Direction.INPUT, false)
            : null;
  }

  // SIM 校准前置：回填初始 raw rotor/CANcoder 物理位置（θ=π → 0.5 rot）。
  @Override
  protected void prepareCalibration() {
    double initArmMechRot = 0.5; // θ=π → 0.5 rot
    initEncoderRaw = initArmMechRot / config.encoderRatio() + config.encoderOffsetRot();
    double initRotorRot = initArmMechRot * config.gearing();
    pivotSimState.setRawRotorPosition(initRotorRot);
    encoderSimState.setRawPosition(initEncoderRaw);
  }

  // 等待条件：refresh CANcoder 信号后验证已发布回填值（非默认 0）。
  @Override
  protected boolean calibrationSignalReady() {
    BaseStatusSignal.refreshAll(cancoderPositionSignal);
    double publishedRaw = cachedCancoderRaw();
    return !Double.isNaN(initEncoderRaw) && Math.abs(publishedRaw - initEncoderRaw) < 0.01;
  }

  @Override
  public void updateInputs(ArmIOInputs inputs) {
    // 供电 12V。
    pivotSimState.setSupplyVoltage(12.0);
    rollerSimState.setSupplyVoltage(12.0);
    encoderSimState.setSupplyVoltage(12.0);

    // 校准未完成：仅调用共用 IO（含校准入口与信号读取），不推进物理。
    if (!calibrated) {
      super.updateInputs(inputs);
      return;
    }

    // 1. 读取 Phoenix 控制器输出电压。
    double pivotVolts = pivotSimState.getMotorVoltage();
    double rollerVolts = rollerSimState.getMotorVoltage();

    // 2. pivot 物理积分。
    pivotSim.setInputVoltage(pivotVolts);
    pivotSim.update(Constants.LOOP_PERIOD_SECONDS);
    // 3. roller 物理积分：blocked 时冻结位置、速度 0，让 Phoenix 算 stall 电流。
    boolean blocked = rollerBlocked != null && rollerBlocked.get();
    if (!blocked) {
      rollerSim.setInputVoltage(rollerVolts);
      rollerSim.update(Constants.LOOP_PERIOD_SECONDS);
    }

    // 4. 物理真值 → 机构转数 → chassis-frame 转子转数 → 回填 SimState。
    double thetaRad = pivotSim.getAngle() + Q_OFFSET;
    double armMechRot = thetaRad / (2.0 * Math.PI);
    double pivotRotorRot = armMechRot * config.gearing();
    double pivotRotorRps = (pivotSim.getVelocity() / (2.0 * Math.PI)) * config.gearing();
    pivotSimState.setRawRotorPosition(pivotRotorRot);
    pivotSimState.setRotorVelocity(pivotRotorRps);

    // roller 转子转数 = 角度（rad）/ 2π × reduction（reduction=1）。
    double rollerRotorRot =
        rollerSim.getAngularPosition() / (2.0 * Math.PI) * config.rollerReduction();
    double rollerRotorRps =
        blocked ? 0.0 : rollerSim.getAngularVelocity() / (2.0 * Math.PI) * config.rollerReduction();
    rollerSimState.setRawRotorPosition(rollerRotorRot);
    rollerSimState.setRotorVelocity(rollerRotorRps);

    // 5. CANcoder sim 位置（连续，厂商保留 setPosition 校准效果）。
    //    校准后连续 raw 由当前物理真值回填。
    double encoderRaw = armMechRot / config.encoderRatio() + config.encoderOffsetRot();
    encoderSimState.setRawPosition(encoderRaw);

    // 6. 共用 IO 读取 StatusSignal。
    super.updateInputs(inputs);
  }

  @Override
  public void close() {
    super.close();
    if (rollerBlockedDevice != null) {
      rollerBlockedDevice.close();
    }
  }
}
