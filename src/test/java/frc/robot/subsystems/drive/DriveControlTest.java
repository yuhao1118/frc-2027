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
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.system.Timer;

class DriveControlTest {
  @Test
  void velocityAndNativeWheelTargetsTakeSeparateOutputPaths() {
    assertTrue(HAL.initialize());
    for (var config : List.of(DriveConfig.combatA(), DriveConfig.combatB())) {
      var io = new FakeDriveIO();
      var state = new PoseState(Timer::getTimestamp);
      try (var drive = new Drive(io, config, () -> false, Timer::getTimestamp, state)) {
        drive.readInputs();
        drive.resetPose(Pose2d.ZERO);
        double max = config.limits().maxVelocity();
        drive.runVelocity(new ChassisVelocities(max, 0, 0));
        drive.runVelocity(new ChassisVelocities(max, max, 0));
        assertEquals(max / Math.sqrt(2), io.requestedVelocity.vx, 1e-9);
        assertEquals(io.requestedVelocity.vx, io.requestedVelocity.vy, 1e-9);
        assertNull(io.targets);
        var turn = new ChassisVelocities(.7, 1.2, 2.5);
        drive.runVelocity(turn);
        assertEquals(turn.discretize(.010), io.requestedVelocity);

        var wheels = drive.moduleVelocities();
        var rest = new SwerveSetpoint(state.getVelocity(), wheels, DriveFeedforwards.zeros(4));
        var generator =
            new SwerveSetpointGenerator(drive.getRobotConfig(), config.limits().maxSteerRate());
        var step = generator.generateSetpoint(rest, new ChassisVelocities(1, 0, 0), .010);
        drive.runSetpoint(step);
        assertSame(step.moduleStates(), io.targets);
        assertArrayEquals(step.feedforwards().robotRelativeForcesXNewtons(), io.forceX, 1e-9);
        assertArrayEquals(step.feedforwards().robotRelativeForcesYNewtons(), io.forceY, 1e-9);
        assertEquals(4, io.velocityWrites);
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
