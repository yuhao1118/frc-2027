// 无设备的分轴准入与读回检查。仅用隔离的测试参数构造配置，不向设备下发。
// 核对两车、四组合、反馈单位、许可与回退，不把本测试值作为候选标定。
package frc.robot.subsystems.drive;

import static com.ctre.phoenix6.swerve.SwerveModuleConstants.ClosedLoopOutputType.*;
import static org.junit.jupiter.api.Assertions.*;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.swerve.SwerveModuleConstants.ClosedLoopOutputType;
import frc.robot.Constants.Mode;
import frc.robot.generated.TunerConstants6766;
import frc.robot.subsystems.drive.DriveControl.Axis;
import frc.robot.subsystems.drive.DriveControl.CurrentGains;
import java.util.List;
import org.junit.jupiter.api.Test;

class DriveControlTest {
  private static DriveConfig choose(DriveConfig config, DriveControl control) {
    return new DriveConfig(config.id(), config.calibrationVersion(), config.drive(), control);
  }

  private static CurrentGains fixture(DriveConfig config, Mode mode, Axis axis, String unit) {
    double testPeak = 20;
    if (axis == Axis.DRIVE) testPeak = config.drive().slipCurrentAmps();
    return new CurrentGains(
        config.id(),
        mode,
        axis,
        config.drive().motor(),
        config.calibrationVersion(),
        unit,
        true,
        testPeak,
        1,
        .02,
        .04,
        .05);
  }

  @Test
  void noUncalibratedAxisCanFallBackToVoltage() {
    for (var mode : List.of(Mode.SIM, Mode.COMBAT_A, Mode.COMBAT_B)) {
      var vehicle = DriveConfig.combatA();
      if (mode == Mode.COMBAT_B) vehicle = DriveConfig.combatB();
      for (var drive : ClosedLoopOutputType.values()) {
        for (var steer : ClosedLoopOutputType.values()) {
          var choice = new DriveControl(drive, steer, null, null);
          var config = choose(vehicle, choice);
          if (drive == Voltage && steer == Voltage) {
            var modules = DriveAssembly.modules(mode, config);
            assertEquals(4, modules.length);
            for (int i = 0; i < 4; i++) {
              var m = modules[i];
              var location = config.drive().locations().get(i);
              assertEquals(location.getX(), m.LocationX);
              assertEquals(location.getY(), m.LocationY);
              if (mode == Mode.SIM) assertEquals(0, m.CouplingGearRatio);
              else assertEquals(config.drive().couplingRatio(), m.CouplingGearRatio);
              assertEquals(Voltage, m.DriveMotorClosedLoopOutput);
              assertEquals(Voltage, m.SteerMotorClosedLoopOutput);
            }
          } else {
            String why =
                assertThrows(
                        IllegalArgumentException.class, () -> DriveAssembly.modules(mode, config))
                    .getMessage();
            assertEquals(drive == TorqueCurrentFOC, why.contains("DRIVE"));
            assertEquals(steer == TorqueCurrentFOC, why.contains("STEER"));
          }
        }
      }
    }
  }

  @Test
  void isolatedCandidateCannotCrossVehicleAxisModeOrUnits() {
    var a = DriveConfig.combatA();
    var b = DriveConfig.combatB();
    var control =
        new DriveControl(TorqueCurrentFOC, Voltage, fixture(a, Mode.SIM, Axis.DRIVE, "A"), null);
    assertThrows(IllegalArgumentException.class, () -> control.check(Mode.SIM, b));
    assertThrows(IllegalArgumentException.class, () -> control.check(Mode.COMBAT_A, a));
    assertThrows(
        IllegalArgumentException.class,
        () ->
            new DriveControl(Voltage, TorqueCurrentFOC, null, control.driveGains())
                .check(Mode.SIM, a));
    assertThrows(
        IllegalArgumentException.class,
        () ->
            new DriveControl(TorqueCurrentFOC, Voltage, fixture(a, Mode.SIM, Axis.DRIVE, "V"), null)
                .check(Mode.SIM, a));
    assertThrows(IllegalArgumentException.class, () -> DriveAssembly.modules(Mode.REPLAY, a));
    assertThrows(IllegalArgumentException.class, () -> DriveAssembly.modules(Mode.COMBAT_B, a));
  }

  @Test
  void eachCombinationUsesPrivateModuleCopiesAndRestoresOriginalVoltageGains() {
    var config = DriveConfig.combatA();
    var original = TunerConstants6766.FrontLeft;
    double driveP = original.DriveMotorGains.kP;
    double steerP = original.SteerMotorGains.kP;
    for (var drive : ClosedLoopOutputType.values()) {
      for (var steer : ClosedLoopOutputType.values()) {
        var choice =
            new DriveControl(
                drive,
                steer,
                fixture(config, Mode.SIM, Axis.DRIVE, "A"),
                fixture(config, Mode.SIM, Axis.STEER, "A"));
        var selected = DriveAssembly.modules(Mode.SIM, choose(config, choice));
        for (var m : selected) {
          assertEquals(drive, m.DriveMotorClosedLoopOutput);
          assertEquals(steer, m.SteerMotorClosedLoopOutput);
          if (drive == Voltage) assertEquals(driveP, m.DriveMotorGains.kP);
          else assertEquals(1, m.DriveMotorGains.kP);
          if (steer == Voltage) assertEquals(steerP, m.SteerMotorGains.kP);
          else assertEquals(1, m.SteerMotorGains.kP);
        }
        assertTrue(choice.matchesMode(0, "Velocity" + drive.name()));
        assertTrue(choice.matchesMode(7, "Position" + steer.name()));
        assertFalse(choice.matchesMode(3, "Position" + steer.name()));
        assertFalse(choice.matchesMode(4, "DisabledOutput"));
        selected[0].DriveMotorGains.kP = 777;
        selected[0].SteerMotorGains.kP = 888;
        assertNotSame(original.SteerMotorInitialConfigs, selected[0].SteerMotorInitialConfigs);
        assertEquals(driveP, DriveAssembly.modules(Mode.SIM, config)[0].DriveMotorGains.kP);
        assertEquals(steerP, original.SteerMotorGains.kP);
        assertNotEquals(0, original.CouplingGearRatio);
      }
    }
  }

  @Test
  void noLicenseMismatchedOutputChangedGainOrWrongReverseLimitBlocksActivation() {
    var gains = fixture(DriveConfig.combatA(), Mode.SIM, Axis.DRIVE, "A");
    var read = new TalonFXConfiguration();
    read.Slot0 = gains.slot();
    read.TorqueCurrent.withPeakForwardTorqueCurrent(60).withPeakReverseTorqueCurrent(-60);
    DriveControl.checkCurrentReadback(gains, true, TorqueCurrentFOC, read);
    assertThrows(
        IllegalStateException.class,
        () -> DriveControl.checkCurrentReadback(gains, false, TorqueCurrentFOC, read));
    assertThrows(
        IllegalStateException.class,
        () -> DriveControl.checkCurrentReadback(gains, true, Voltage, read));
    read.Slot0.kP = Double.NaN;
    assertThrows(
        IllegalStateException.class,
        () -> DriveControl.checkCurrentReadback(gains, true, TorqueCurrentFOC, read));
    read.Slot0 = gains.slot();
    read.TorqueCurrent.PeakReverseTorqueCurrent = -55;
    assertThrows(
        IllegalStateException.class,
        () -> DriveControl.checkCurrentReadback(gains, true, TorqueCurrentFOC, read));
  }
}
