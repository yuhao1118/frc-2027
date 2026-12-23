// COMBAT_A 的控制器端口与机械安装。只复用机器人创建的 SimState，电机请求由原 IO 负责。
// 轮序为 FL、FR、BL、BR。电梯主从安装方向相反，零位偏差只作用于转子读数。
package frc.sim.combata;

import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.sim.CANcoderSimState;
import com.ctre.phoenix6.sim.ChassisReference;
import com.ctre.phoenix6.sim.TalonFXSimState;
import frc.robot.RobotContainer.SimHardware.Ports;
import frc.robot.generated.TunerConstants6766;
import frc.robot.subsystems.drive.DriveIOSim;
import frc.robot.subsystems.elevator.ElevatorConfig;
import frc.robot.subsystems.elevator.ElevatorIOSim;
import frc.sim.subzero.ArmModel;
import frc.sim.subzero.ElevatorModel;
import frc.sim.subzero.IntakeModel;
import java.util.ArrayList;
import java.util.List;
import org.frcsim.physics.SwerveChassis;
import org.frcsim.physics.SwerveChassis.Axis;
import org.frcsim.wpilib.phoenix.PhoenixElevator;
import org.frcsim.wpilib.phoenix.PhoenixJointMotor;
import org.frcsim.wpilib.phoenix.PhoenixRoller;
import org.frcsim.wpilib.phoenix.PhoenixSwerve;
import org.frcsim.wpilib.phoenix.PhoenixSwerve.Mount;
import org.frcsim.wpilib.phoenix.PhoenixSwerve.Wheel;
import org.wpilib.math.system.DCMotor;
import org.wpilib.simulation.ElevatorSim;

public final class Actuators {
  private Actuators() {}

  public static PhoenixSwerve drive(DriveIOSim.Ports drive) {
    var wheels = new ArrayList<Wheel>();
    var modules =
        List.of(
            TunerConstants6766.FrontLeft,
            TunerConstants6766.FrontRight,
            TunerConstants6766.BackLeft,
            TunerConstants6766.BackRight);
    var motor = DCMotor.getKrakenX60Foc(1);
    for (int i = 0; i < modules.size(); i++) {
      var port = drive.modules().get(i);
      var config = modules.get(i);
      kraken(port.drive());
      kraken(port.steer());
      wheels.add(
          new Wheel(
              port.drive(),
              port.steer(),
              port.encoder(),
              config,
              Mount.nominal(config),
              motor,
              motor));
    }
    return new PhoenixSwerve(drive.pigeon(), wheels);
  }

  private static void kraken(TalonFXSimState motor) {
    var status = motor.setMotorType(TalonFXSimState.MotorType.KrakenX60);
    if (!status.isOK()) throw new IllegalStateException("无法设置模拟电机型号 " + status);
  }

  public static PhoenixElevator elevator(ElevatorIOSim.Ports ports, ElevatorConfig config) {
    ports.leader().Orientation = ChassisReference.Clockwise_Positive;
    ports.follower().Orientation = ChassisReference.CounterClockwise_Positive;
    if (!config.motorModel().equals("KrakenX60Foc") || config.motorCount() != 2)
      throw new IllegalArgumentException("本车电梯需要两台 Kraken X60 FOC");
    kraken(ports.leader());
    kraken(ports.follower());
    var model =
        new ElevatorSim(
            DCMotor.getKrakenX60Foc(config.motorCount()),
            config.gearing(),
            config.carriageMassKg(),
            config.spoolRadiusMeters(),
            config.minMeters(),
            config.maxMeters(),
            config.gravity(),
            .60);
    return new PhoenixElevator(
        ports.leader(),
        ports.follower(),
        model,
        config.gearing() / config.metersPerMechRotation(),
        .30);
  }

  /** 两台电机各自交付卷筒扭矩，两个 slide 的和才是滑架行程。 */
  public static final class Lift {
    private final PhoenixJointMotor leader;
    private final PhoenixJointMotor follower;
    private final Axis stage;
    private final Axis carriage;

    public Lift(ElevatorIOSim.Ports ports, SwerveChassis car) {
      var model = DCMotor.getKrakenX60Foc(1);
      kraken(ports.leader());
      kraken(ports.follower());
      leader = new PhoenixJointMotor(ports.leader(), model, ElevatorModel.REDUCTION, true, true);
      // Follower(Opposed) 跟随的是相反的电桥方向，运行时有效反相与主机相反。
      follower =
          new PhoenixJointMotor(ports.follower(), model, ElevatorModel.REDUCTION, false, false);
      stage = car.axis(ElevatorModel.STAGE);
      carriage = car.axis(ElevatorModel.CARRIAGE);
      writeSensors(.005);
    }

    public void readOutputs(double volts) {
      stage.apply(ElevatorModel.stageForce(leader.torque(volts) + follower.torque(volts)));
    }

    public void writeSensors(double dt) {
      var a = stage.read();
      var b = carriage.read();
      double radians = ElevatorModel.drumAngle(a.position() + b.position() + .30);
      double rate = ElevatorModel.drumAngle(a.velocity() + b.velocity());
      leader.write(radians, rate, dt);
      follower.write(radians, rate, dt);
    }
  }

  record Rollers(double arm, double intake, double centering) {}

  interface Mechanisms {
    void readOutputs(double volts);

    Rollers writeSensors(double dt);
  }

  static Mechanisms connect(Ports ports, SwerveChassis car, MaterialSimulation material) {
    if (ports.tools() != null) return new SuperstructureMotors(ports, car, material);
    var lift = elevator(ports.elevator(), ElevatorConfig.combatA());
    return new Mechanisms() {
      @Override
      public void readOutputs(double volts) {
        lift.readOutputs(volts);
      }

      @Override
      public Rollers writeSensors(double dt) {
        lift.advance(dt);
        return null;
      }
    };
  }

  private static final class SuperstructureMotors implements Mechanisms {
    private final Lift lift;
    private final MaterialSimulation material;
    private final Axis arm;
    private final Axis intake;
    private final PhoenixJointMotor armPivot;
    private final PhoenixJointMotor intakePivot;
    private final PhoenixRoller armRoller;
    private final PhoenixRoller intakeRoller;
    private final PhoenixRoller centering;
    private final CANcoderSimState encoder;

    SuperstructureMotors(Ports ports, SwerveChassis car, MaterialSimulation material) {
      this.material = material;
      lift = new Lift(ports.elevator(), car);
      arm = car.axis(ArmModel.PIVOT);
      intake = car.axis(IntakeModel.PIVOT);
      var a = ports.tools().arm();
      var i = ports.tools().intake();
      armPivot = motor(a.pivot(), ArmModel.REDUCTION, true);
      intakePivot = motor(i.pivot(), IntakeModel.REDUCTION, true);
      armRoller = new PhoenixRoller(motor(a.roller(), 1, false), ArmModel.ROLLER_INERTIA);
      intakeRoller = new PhoenixRoller(motor(i.roller(), 1, true), IntakeModel.ROLLER_INERTIA);
      centering = new PhoenixRoller(motor(i.centering(), 1, true), IntakeModel.ROLLER_INERTIA);
      encoder = a.encoder();
      writePivots(PhysicsLoop.PERIOD);
    }

    private static PhoenixJointMotor motor(TalonFXSimState port, double ratio, boolean clockwise) {
      kraken(port);
      return new PhoenixJointMotor(port, DCMotor.getKrakenX60Foc(1), ratio, clockwise, clockwise);
    }

    @Override
    public void readOutputs(double volts) {
      check(encoder.setSupplyVoltage(volts));
      lift.readOutputs(volts);
      arm.apply(armPivot.torque(volts));
      intake.apply(intakePivot.torque(volts));
      armRoller.readOutputs(volts);
      intakeRoller.readOutputs(volts);
      centering.readOutputs(volts);
    }

    @Override
    public Rollers writeSensors(double dt) {
      lift.writeSensors(dt);
      writePivots(dt);
      return new Rollers(
          armRoller.advance(dt, material.blocked()),
          intakeRoller.advance(dt, false),
          centering.advance(dt, false));
    }

    private void writePivots(double dt) {
      var a = arm.read();
      var i = intake.read();
      armPivot.write(a.position(), a.velocity(), dt);
      check(encoder.setRawPosition(ArmModel.encoderTurns(a.position())));
      check(encoder.setVelocity(a.velocity() / (2 * Math.PI * ArmModel.ENCODER_RATIO)));
      intakePivot.write(i.position(), i.velocity(), dt);
    }

    private static void check(StatusCode status) {
      if (!status.isOK()) throw new IllegalStateException("手臂编码器反馈失败 " + status);
    }
  }
}
