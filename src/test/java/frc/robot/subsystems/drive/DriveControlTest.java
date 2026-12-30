// 核对本车电压标定与装配副本隔离。
// 响应试验和设备反馈分别由 DriveResponseTest、DriveIOSimTest 验证。
package frc.robot.subsystems.drive;

import static com.ctre.phoenix6.swerve.SwerveModuleConstants.ClosedLoopOutputType.Voltage;
import static org.junit.jupiter.api.Assertions.*;

import com.pathplanner.lib.util.DriveFeedforwards;
import com.pathplanner.lib.util.swerve.SwerveSetpoint;
import com.pathplanner.lib.util.swerve.SwerveSetpointGenerator;
import frc.robot.Constants.Mode;
import frc.robot.generated.TunerConstants6766;
import frc.robot.robotstate.PoseState;
import frc.robot.support.FakeDriveIO;
import java.util.List;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.system.Timer;
import org.wpilib.tunable.MockTunableBackend;
import org.wpilib.tunable.TunableRegistry;

class DriveControlTest {
  @Test
  void oneNativeStepPerTickSuppliesAllFourWheelForcesForBothCars() {
    assertTrue(HAL.initialize());
    TunableRegistry.registerBackend("/Pathfinding", new MockTunableBackend());
    for (var config : List.of(DriveConfig.combatA(), DriveConfig.combatB())) {
      var model = config.drive();
      var io = new FakeDriveIO();
      var state = new PoseState(Timer::getTimestamp);
      try (var drive = new Drive(io, config, () -> false, Timer::getTimestamp, state)) {
        var robot = drive.robotConfig();
        var generator = new SwerveSetpointGenerator(robot, model.maxSteerRate());
        var wheels = new SwerveDriveKinematics(model.moduleTranslations());
        var rest =
            new SwerveSetpoint(
                io.measuredVelocity,
                wheels.toSwerveModuleVelocities(io.measuredVelocity),
                DriveFeedforwards.zeros(4));
        var expected = rest;
        var phases =
            List.of(
                new ChassisVelocities(),
                new ChassisVelocities(2, 0, 0),
                new ChassisVelocities(.7, 1.2, 2.5),
                new ChassisVelocities(0, -1, -2),
                new ChassisVelocities(1, .4, .1));
        for (var request : phases) {
          if (request == phases.getLast()) {
            drive.stop();
            expected = rest;
          }
          io.batteryVolts = 12;
          if (request.vy < 0) {
            io.batteryVolts = 8;
          }
          drive.readInputs();
          for (int tick = 0; tick < 50; tick++) {
            expected = generator.generateSetpoint(expected, request, null, .010, io.batteryVolts);
            drive.runVelocity(request);
            for (int i = 0; i < 4; i++) {
              assertEquals(expected.moduleStates()[i].velocity, io.targets[i].velocity, 1e-9);
              assertEquals(expected.moduleStates()[i].angle, io.targets[i].angle);
            }
            assertArrayEquals(
                expected.feedforwards().robotRelativeForcesXNewtons(), io.forceX, 1e-9);
            assertArrayEquals(
                expected.feedforwards().robotRelativeForcesYNewtons(), io.forceY, 1e-9);
          }
        }
        assertEquals(250, io.velocityWrites);
      }
    }
  }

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
