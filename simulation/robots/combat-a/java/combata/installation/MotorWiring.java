// COMBAT_A 的控制器端口与机械安装。只复用机器人创建的 SimState，电机请求由原 IO 负责。
// 轮序为 FL、FR、BL、BR。电梯主从安装方向相反，零位偏差只作用于转子读数。
package combata.installation;

import com.ctre.phoenix6.sim.ChassisReference;
import com.ctre.phoenix6.sim.TalonFXSimState;
import ctre.PhoenixElevator;
import ctre.PhoenixSwerve;
import ctre.PhoenixSwerve.Mount;
import ctre.PhoenixSwerve.Wheel;
import frc.robot.generated.TunerConstants6766;
import frc.robot.subsystems.drive.DriveIOSim;
import frc.robot.subsystems.elevator.ElevatorConfig.Mechanics;
import frc.robot.subsystems.elevator.ElevatorIOSim;
import java.util.ArrayList;
import java.util.List;
import org.wpilib.math.system.DCMotor;
import org.wpilib.simulation.ElevatorSim;

public final class MotorWiring {
  private MotorWiring() {}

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

    if (!status.isOK()) {
      throw new IllegalStateException("无法设置模拟电机型号 " + status);
    }
  }

  public static PhoenixElevator elevator(ElevatorIOSim.Ports ports, Mechanics mechanics) {
    ports.leader().Orientation = ChassisReference.Clockwise_Positive;
    ports.follower().Orientation = ChassisReference.CounterClockwise_Positive;

    if (!mechanics.motorModel().equals("KrakenX60Foc") || mechanics.motorCount() != 2) {
      throw new IllegalArgumentException("本车电梯需要两台 Kraken X60 FOC");
    }

    kraken(ports.leader());
    kraken(ports.follower());
    var model =
        new ElevatorSim(
            DCMotor.getKrakenX60Foc(mechanics.motorCount()),
            mechanics.gearing(),
            mechanics.carriageMassKg(),
            mechanics.spoolRadiusMeters(),
            mechanics.minMeters(),
            mechanics.maxMeters(),
            mechanics.gravity(),
            .60);

    return new PhoenixElevator(
        ports.leader(),
        ports.follower(),
        model,
        mechanics.gearing() / mechanics.metersPerMechRotation(),
        .30);
  }
}
