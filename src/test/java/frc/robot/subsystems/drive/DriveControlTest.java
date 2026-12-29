// 核对本车电压标定与装配副本隔离。
// 响应试验和设备反馈分别由 DriveResponseTest、DriveIOSimTest 验证。
package frc.robot.subsystems.drive;

import static com.ctre.phoenix6.swerve.SwerveModuleConstants.ClosedLoopOutputType.Voltage;
import static org.junit.jupiter.api.Assertions.*;

import frc.robot.Constants.Mode;
import frc.robot.generated.TunerConstants6766;
import java.util.List;
import org.junit.jupiter.api.Test;

class DriveControlTest {
  @Test
  void onlyTheSelectedVehicleCanCreateModules() {
    var a = DriveConfig.combatA();
    var b = DriveConfig.combatB();

    assertThrows(IllegalArgumentException.class, () -> DriveAssembly.modules(Mode.REPLAY, a));
    assertThrows(IllegalArgumentException.class, () -> DriveAssembly.modules(Mode.COMBAT_B, a));
    assertThrows(IllegalArgumentException.class, () -> DriveAssembly.modules(Mode.SIM, b));
    assertThrows(IllegalArgumentException.class, () -> DriveAssembly.modules(Mode.COMBAT_A, b));

    for (var modules :
        List.of(DriveAssembly.modules(Mode.COMBAT_A, a), DriveAssembly.modules(Mode.COMBAT_B, b))) {
      for (var module : modules) {
        assertEquals(Voltage, module.DriveMotorClosedLoopOutput);
        assertEquals(Voltage, module.SteerMotorClosedLoopOutput);
      }
    }
  }

  @Test
  void simulatedModulesCannotChangeGeneratedGainsOrChassisCoupling() {
    var a = DriveConfig.combatA();
    var generated = TunerConstants6766.FrontLeft;
    var simulated = DriveAssembly.modules(Mode.SIM, a)[0];

    assertNotSame(generated.DriveMotorGains, simulated.DriveMotorGains);
    assertNotSame(generated.SteerMotorGains, simulated.SteerMotorGains);
    assertNotSame(generated.DriveMotorInitialConfigs, simulated.DriveMotorInitialConfigs);
    assertNotSame(generated.SteerMotorInitialConfigs, simulated.SteerMotorInitialConfigs);
    assertEquals(0, simulated.CouplingGearRatio);

    simulated.DriveMotorGains.kP += 1;
    simulated.SteerMotorGains.kV += 1;
    var real = DriveAssembly.modules(Mode.COMBAT_A, a)[0];

    assertEquals(generated.CouplingGearRatio, real.CouplingGearRatio);
    assertEquals(generated.DriveMotorGains.kP, real.DriveMotorGains.kP);
    assertEquals(generated.SteerMotorGains.kV, real.SteerMotorGains.kV);
    assertNotEquals(simulated.DriveMotorGains.kP, real.DriveMotorGains.kP);
    assertNotEquals(simulated.SteerMotorGains.kV, real.SteerMotorGains.kV);
  }
}
