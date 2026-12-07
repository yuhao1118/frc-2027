// intake 仿真 IO：继承 IntakeIOPhoenix 复用配置/请求/信号读取。
// pivot 桥接 TalonFXSimState 与 SingleJointedArmSim（q=π/2-intakeAngle，Vsim=-Vcontroller）。
// roller/centering 桥接 DCMotorSim。linebreak 用 DIOSim 回填共用 DigitalInput 读取。
package frc.robot.subsystems.intake;

import com.ctre.phoenix6.sim.ChassisReference;
import com.ctre.phoenix6.sim.TalonFXSimState;
import frc.robot.Constants;
import org.wpilib.hardware.hal.SimBoolean;
import org.wpilib.hardware.hal.SimDevice;
import org.wpilib.hardware.hal.SimDevice.Direction;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.system.Models;
import org.wpilib.simulation.DCMotorSim;
import org.wpilib.simulation.DIOSim;
import org.wpilib.simulation.SingleJointedArmSim;

/** 仿真 intake IO：pivot + roller/centering 桥接官方 SimState 与 WPILib 物理模型。 */
public final class IntakeIOSim extends IntakeIOPhoenix {
  // 简化竖直收起：q=π/2-intakeAngle（intakeAngle 向下正），Vsim=-Vcontroller。
  private static final double Q_OFFSET = Math.PI / 2.0;

  private final SingleJointedArmSim pivotSim;
  private final DCMotorSim rollerSim;
  private final DCMotorSim centeringSim;
  // pivot/roller/centering Orientation=CW（机械安装与 Inverted=Clockwise_Positive 一致）。
  private final TalonFXSimState pivotSimState;
  private final TalonFXSimState rollerSimState;
  private final TalonFXSimState centeringSimState;
  // linebreak：DIOSim 回填共用 DigitalInput；SimDevice 供 Trae 脚本设置 clear。
  private final DIOSim linebreakSim;
  private final SimDevice linebreakDevice;
  private final SimBoolean linebreakClear;

  public IntakeIOSim(IntakeConfig config) {
    super(config);
    pivotSimState = pivotMotor.getSimState();
    pivotSimState.Orientation = ChassisReference.Clockwise_Positive;
    rollerSimState = rollerMotor.getSimState();
    rollerSimState.Orientation = ChassisReference.Clockwise_Positive;
    centeringSimState = centeringMotor.getSimState();
    centeringSimState.Orientation = ChassisReference.Clockwise_Positive;
    pivotSimState.setMotorType(TalonFXSimState.MotorType.KrakenX60);
    rollerSimState.setMotorType(TalonFXSimState.MotorType.KrakenX60);
    centeringSimState.setMotorType(TalonFXSimState.MotorType.KrakenX60);

    DCMotor motor = DCMotor.getKrakenX60Foc(1);
    // q=π/2-intakeAngle；intakeAngle 0..126° → q π/2..π/2-126°。min/max 对调。
    pivotSim =
        new SingleJointedArmSim(
            motor,
            config.gearing(),
            config.jKgM2(),
            config.armLengthMeters(),
            Q_OFFSET - config.maxRad(),
            Q_OFFSET - config.minRad(),
            true,
            Q_OFFSET); // startAngle: q=π/2 → intakeAngle=0（Up 收起）
    var rollerModel =
        Models.singleJointedArmFromPhysicalConstants(
            motor, config.rollerJKgM2(), config.rollerReduction());
    rollerSim = new DCMotorSim(rollerModel, motor);
    var centeringModel =
        Models.singleJointedArmFromPhysicalConstants(
            motor, config.centeringJKgM2(), config.centeringReduction());
    centeringSim = new DCMotorSim(centeringModel, motor);
    // DIOSim 回填共用 DigitalInput 读取（DIO channel = linebreakChannel）。
    linebreakSim = new DIOSim(config.linebreakChannel());
    linebreakSim.setInitialized(true);
    // SimDevice 供 Trae 脚本设置 clear（true=通/无料）。
    linebreakDevice = SimDevice.create("sim:intake:linebreak");
    linebreakClear =
        linebreakDevice != null
            ? linebreakDevice.createBoolean("clear", Direction.INPUT, true)
            : null;
  }

  @Override
  public void updateInputs(IntakeIOInputs inputs) {
    // 供电 12V。
    pivotSimState.setSupplyVoltage(12.0);
    rollerSimState.setSupplyVoltage(12.0);
    centeringSimState.setSupplyVoltage(12.0);

    // 1. 读取 Phoenix 控制器 chassis-frame 输出电压。
    double pivotVolts = pivotSimState.getMotorVoltage();
    double rollerVolts = rollerSimState.getMotorVoltage();
    double centeringVolts = centeringSimState.getMotorVoltage();

    // 2. pivot 物理积分（简化竖直模型：q=π/2-intakeAngle，Vsim=-Vcontroller）。
    pivotSim.setInputVoltage(-pivotVolts);
    pivotSim.update(Constants.LOOP_PERIOD_SECONDS);
    // 3. roller/centering 物理积分。
    rollerSim.setInputVoltage(rollerVolts);
    rollerSim.update(Constants.LOOP_PERIOD_SECONDS);
    centeringSim.setInputVoltage(centeringVolts);
    centeringSim.update(Constants.LOOP_PERIOD_SECONDS);

    // 4. 物理真值 → 机构转数 → chassis-frame 转子转数 → 回填 SimState。
    // intakeAngle = π/2 - q（向下正）；velocity = -qdot。
    double intakeRad = Q_OFFSET - pivotSim.getAngle();
    double intakeVelRadS = -pivotSim.getVelocity();
    double intakeMechRot = intakeRad / (2.0 * Math.PI);
    double pivotRotorRot = intakeMechRot * config.gearing();
    double pivotRotorRps = (intakeVelRadS / (2.0 * Math.PI)) * config.gearing();
    pivotSimState.setRawRotorPosition(pivotRotorRot);
    pivotSimState.setRotorVelocity(pivotRotorRps);

    // roller/centering 转子转数 = 角度（rad）/ 2π × reduction。
    rollerSimState.setRawRotorPosition(
        rollerSim.getAngularPosition() / (2.0 * Math.PI) * config.rollerReduction());
    rollerSimState.setRotorVelocity(
        rollerSim.getAngularVelocity() / (2.0 * Math.PI) * config.rollerReduction());
    centeringSimState.setRawRotorPosition(
        centeringSim.getAngularPosition() / (2.0 * Math.PI) * config.centeringReduction());
    centeringSimState.setRotorVelocity(
        centeringSim.getAngularVelocity() / (2.0 * Math.PI) * config.centeringReduction());

    // 5. linebreak：SimDevice clear → DIOSim 回填共用 DigitalInput。
    if (linebreakClear != null) {
      // DIO: true=高电平=通/无料，false=低电平=挡/有料。clear=true → DIO true。
      linebreakSim.setValue(linebreakClear.get());
    }

    // 6. 共用 IO 读取 StatusSignal（含 linebreak.get()、rollerVolts、centeringVolts），不覆盖 inputs。
    super.updateInputs(inputs);
  }

  @Override
  public void close() {
    super.close();
    if (linebreakDevice != null) {
      linebreakDevice.close();
    }
  }
}
