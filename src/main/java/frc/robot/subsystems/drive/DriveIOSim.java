// SIM 复用完整 Phoenix 配置和读取逻辑，行走轴、转向轴在私有配置中解耦。
// 向桌面接线只交出已有设备的模拟端口。物理推进、摆位、观测均由外部环境负责。
package frc.robot.subsystems.drive;

import com.ctre.phoenix6.sim.CANcoderSimState;
import com.ctre.phoenix6.sim.Pigeon2SimState;
import com.ctre.phoenix6.sim.TalonFXSimState;
import frc.robot.Constants.Mode;
import frc.robot.generated.TunerConstants6766;
import frc.robot.lib.hardware.ctre.TalonFXLimitWriter;
import java.util.ArrayList;
import java.util.List;

public final class DriveIOSim extends DriveIOPhoenix {
  public record Module(TalonFXSimState drive, TalonFXSimState steer, CANcoderSimState encoder) {}

  public record Ports(Pigeon2SimState pigeon, List<Module> modules) {}

  public DriveIOSim(DriveConfig config, TalonFXLimitWriter limitWriter) {
    super(
        limitWriter,
        config,
        TunerConstants6766.DrivetrainConstants,
        DriveAssembly.modules(Mode.SIM, config));
  }

  public Ports ports() {
    var endpoints = new ArrayList<Module>();

    for (var device : drivetrain.getModules()) {
      endpoints.add(
          new Module(
              device.getDriveMotor().getSimState(),
              device.getSteerMotor().getSimState(),
              device.getEncoder().getSimState()));
    }

    return new Ports(drivetrain.getPigeon2().getSimState(), List.copyOf(endpoints));
  }
}
