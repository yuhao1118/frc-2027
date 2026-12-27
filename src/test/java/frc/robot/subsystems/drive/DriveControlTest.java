// 无设备的分轴准入与读回检查。仅用隔离的测试参数构造配置，不向设备下发。
// 核对两车、四组合、反馈单位、许可与回退，不把本测试值作为候选标定。
package frc.robot.subsystems.drive;

import static com.ctre.phoenix6.swerve.SwerveModuleConstants.ClosedLoopOutputType.*;
import static org.junit.jupiter.api.Assertions.*;

import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.signals.StaticFeedforwardSignValue;
import com.ctre.phoenix6.swerve.SwerveModuleConstants.ClosedLoopOutputType;
import frc.robot.Constants.Mode;
import frc.robot.generated.TunerConstants6766;
import frc.robot.robotstate.PoseState;
import frc.robot.subsystems.drive.DriveConfig.Axis;
import frc.robot.subsystems.drive.DriveConfig.CurrentGains;
import frc.robot.subsystems.drive.DriveConfig.DriveControl;
import frc.robot.subsystems.drive.DriveIO.DriveIOInputs;
import frc.robot.support.FakeDriveIO;
import java.util.ArrayDeque;
import java.util.Arrays;
import java.util.List;
import java.util.function.BooleanSupplier;
import org.junit.jupiter.api.Tag;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.CsvSource;
import org.junit.jupiter.params.provider.EnumSource;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.system.Timer;

class DriveControlTest {
  private static DriveConfig choose(DriveConfig config, DriveControl control) {
    return new DriveConfig(config.id(), config.calibrationVersion(), config.drive(), control);
  }

  // 合成记录独立给出所属车、轴和版本，不能从待查配置抄回。
  private static CurrentGains fixture(Mode mode, Axis axis) {
    String id = "6766-A";

    if (mode == Mode.COMBAT_B) {
      id = "12429-B";
    }

    if (axis == Axis.DRIVE) {
      return new CurrentGains(
          id, mode, axis, "KrakenX60", "test-chassis-20261220", "A", true, 60, 1, .02, .04, .05);
    }

    return new CurrentGains(
        id, mode, axis, "KrakenX60", "test-chassis-20261220", "A", true, 20, 2, .03, .06, .07);
  }

  @Test
  void voltageMetadataAndReplayBoundaryAreUnchanged() {
    var a = DriveConfig.combatA();

    for (var vehicle : List.of(a, DriveConfig.combatB())) {
      assertEquals(
          "DriveControl[drive=Voltage, steer=Voltage, driveGains=null, steerGains=null]",
          vehicle.control().toString());
    }

    assertThrows(IllegalArgumentException.class, () -> DriveAssembly.modules(Mode.REPLAY, a));
    assertThrows(IllegalArgumentException.class, () -> DriveAssembly.modules(Mode.COMBAT_B, a));

    var b = DriveConfig.combatB();

    assertThrows(IllegalArgumentException.class, () -> DriveAssembly.modules(Mode.SIM, b));
    assertThrows(IllegalArgumentException.class, () -> DriveAssembly.modules(Mode.COMBAT_A, b));
  }

  @Test
  void noUncalibratedAxisCanFallBackToVoltage() {
    for (var mode : List.of(Mode.SIM, Mode.COMBAT_A, Mode.COMBAT_B)) {
      var vehicle = DriveConfig.combatA();

      if (mode == Mode.COMBAT_B) {
        vehicle = DriveConfig.combatB();
      }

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

              if (mode == Mode.SIM) {
                assertEquals(0, m.CouplingGearRatio);
              } else {
                assertEquals(config.drive().couplingRatio(), m.CouplingGearRatio);
              }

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

  @ParameterizedTest
  @CsvSource({
    "12429-B, SIM, DRIVE, KrakenX60, test-chassis-20261220, A, true, 60, 1",
    "6766-A, COMBAT_A, DRIVE, KrakenX60, test-chassis-20261220, A, true, 60, 1",
    "6766-A, SIM, STEER, KrakenX60, test-chassis-20261220, A, true, 60, 1",
    "6766-A, SIM, DRIVE, Other, test-chassis-20261220, A, true, 60, 1",
    "6766-A, SIM, DRIVE, KrakenX60, outdated, A, true, 60, 1",
    "6766-A, SIM, DRIVE, KrakenX60, test-chassis-20261220, V, true, 60, 1",
    "6766-A, SIM, DRIVE, KrakenX60, test-chassis-20261220, A, false, 60, 1",
    "6766-A, SIM, DRIVE, KrakenX60, test-chassis-20261220, A, true, 55, 1",
    "6766-A, SIM, DRIVE, KrakenX60, test-chassis-20261220, A, true, 60, NaN"
  })
  void oneWrongFieldBlocksAnOtherwiseValidDriveCandidate(
      String vehicle,
      Mode mode,
      Axis axis,
      String motor,
      String version,
      String unit,
      boolean approved,
      double peak,
      double kP) {
    var gains =
        new CurrentGains(
            vehicle, mode, axis, motor, version, unit, approved, peak, kP, .02, .04, .05);
    var config =
        choose(DriveConfig.combatA(), new DriveControl(TorqueCurrentFOC, Voltage, gains, null));

    assertThrows(IllegalArgumentException.class, () -> config.checkOutputs(Mode.SIM));
  }

  @Test
  void simulationRejectsAChangedSteerModelIndependentlyOfDrive() {
    var steer =
        new CurrentGains(
            "6766-A",
            Mode.SIM,
            Axis.STEER,
            "Other",
            "test-chassis-20261220",
            "A",
            true,
            20,
            2,
            .03,
            .06,
            .07);
    var control = new DriveControl(Voltage, TorqueCurrentFOC, null, steer);
    var config = choose(DriveConfig.combatA(), control);
    var failure = assertThrows(IllegalArgumentException.class, () -> config.checkOutputs(Mode.SIM));

    assertTrue(failure.getMessage().contains("STEER 电机型号不符"));
  }

  @Test
  void theConfirmedDriveAxisStillRequiresAnExactMotorMatch() {
    var drive = fixture(Mode.COMBAT_A, Axis.DRIVE);
    var vehicle = DriveConfig.combatA();
    var valid = choose(vehicle, new DriveControl(TorqueCurrentFOC, Voltage, drive, null));

    assertDoesNotThrow(() -> valid.checkOutputs(Mode.COMBAT_A));

    var other =
        new CurrentGains(
            "6766-A",
            Mode.COMBAT_A,
            Axis.DRIVE,
            "Other",
            "test-chassis-20261220",
            "A",
            true,
            60,
            1,
            .02,
            .04,
            .05);
    var wrong = choose(vehicle, new DriveControl(TorqueCurrentFOC, Voltage, other, null));
    var failure =
        assertThrows(IllegalArgumentException.class, () -> wrong.checkOutputs(Mode.COMBAT_A));

    assertTrue(failure.getMessage().contains("DRIVE 电机型号不符"));
  }

  @ParameterizedTest
  @CsvSource({"COMBAT_A, STEER", "COMBAT_B, DRIVE", "COMBAT_B, STEER"})
  void anApprovedNameCannotProveAnUnconfirmedMotor(Mode mode, Axis axis) {
    var vehicle = DriveConfig.combatA();

    if (mode == Mode.COMBAT_B) {
      vehicle = DriveConfig.combatB();
    }

    var gains = fixture(mode, axis);
    var control = new DriveControl(Voltage, TorqueCurrentFOC, null, gains);

    if (axis == Axis.DRIVE) {
      control = new DriveControl(TorqueCurrentFOC, Voltage, gains, null);
    }

    var config = choose(vehicle, control);
    var failure =
        assertThrows(IllegalArgumentException.class, () -> DriveAssembly.modules(mode, config));

    assertEquals(
        vehicle.id() + " TorqueCurrentFOC 拒绝启动 " + axis + " 缺本车本轴已核实的电机型号", failure.getMessage());
  }

  @Tag("drive")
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
                drive, steer, fixture(Mode.SIM, Axis.DRIVE), fixture(Mode.SIM, Axis.STEER));
        var selected = DriveAssembly.modules(Mode.SIM, choose(config, choice));

        for (var m : selected) {
          assertEquals(drive, m.DriveMotorClosedLoopOutput);
          assertEquals(steer, m.SteerMotorClosedLoopOutput);

          if (drive == Voltage) {
            assertEquals(driveP, m.DriveMotorGains.kP);
          } else {
            assertEquals(1, m.DriveMotorGains.kP);
          }

          if (steer == Voltage) {
            assertEquals(steerP, m.SteerMotorGains.kP);
          } else {
            assertEquals(2, m.SteerMotorGains.kP);

            var initial = assertInstanceOf(TalonFXConfiguration.class, m.SteerMotorInitialConfigs);

            assertEquals(20, initial.TorqueCurrent.PeakForwardTorqueCurrent);
            assertEquals(-20, initial.TorqueCurrent.PeakReverseTorqueCurrent);
          }
        }

        selected[0].DriveMotorGains.kP = 777;
        selected[0].SteerMotorGains.kP = 888;

        assertNotSame(original.SteerMotorInitialConfigs, selected[0].SteerMotorInitialConfigs);
        assertEquals(driveP, DriveAssembly.modules(Mode.SIM, config)[0].DriveMotorGains.kP);
        assertEquals(steerP, original.SteerMotorGains.kP);
        assertNotEquals(0, original.CouplingGearRatio);
      }
    }
  }

  @ParameterizedTest
  @EnumSource(ClosedLoopOutputType.class)
  void onlyCurrentRequiresFreshFeedbackOnFirstRequestAfterIdle(ClosedLoopOutputType output) {
    assertTrue(HAL.initialize());

    var control = DriveControl.voltage();

    if (output == TorqueCurrentFOC) {
      control = new DriveControl(output, Voltage, fixture(Mode.SIM, Axis.DRIVE), null);
    }

    var config = choose(DriveConfig.combatA(), control);
    config.checkOutputs(Mode.SIM);
    var odometry = new FakeDriveIO();
    var io =
        new DriveIO() {
          boolean stale;
          boolean verified = true;
          boolean fault;

          @Override
          public void updateInputs(DriveIOInputs in) {
            odometry.updateInputs(in);
            in.setupVerified = verified;
            in.controlFault = fault;
            in.moduleVelocities = new SwerveModuleVelocity[4];
            Arrays.setAll(in.moduleVelocities, i -> new SwerveModuleVelocity(0, Rotation2d.ZERO));
            Arrays.fill(in.feedbackStatus, "OK");
            Arrays.fill(in.feedbackFrequencyHz, 100);
            Arrays.fill(in.feedbackTimestampSeconds, in.timestampSeconds);

            if (stale) {
              in.feedbackTimestampSeconds[0] -= .08;
            }
          }

          @Override
          public void setModuleTargets(SwerveModuleVelocity[] targets, double[] x, double[] y) {
            odometry.setModuleTargets(targets, x, y);
          }

          @Override
          public void lockWheels() {
            odometry.lockWheels();
          }

          @Override
          public void stop() {
            odometry.stop();
          }
        };
    var pose = new PoseState(Timer::getTimestamp);

    try (var drive = new Drive(io, config, () -> false, Timer::getTimestamp, pose)) {
      var speed = new ChassisVelocities(.2, 0, 0);
      assertFalse(drive.anglesSettled(Rotation2d.ZERO));

      drive.readInputs();
      drive.runVelocity(speed);

      assertEquals(1, odometry.velocityWrites);

      drive.stop();
      io.stale = true;
      drive.readInputs();
      drive.publishState();

      assertTrue(pose.healthy());

      drive.runVelocity(speed);
      drive.pointModules(Rotation2d.ZERO);
      drive.stopWithX();

      if (output == TorqueCurrentFOC) {
        assertEquals(1, odometry.velocityWrites);
        assertFalse(odometry.locked);
        assertTrue(odometry.stopped);
      } else {
        assertEquals(3, odometry.velocityWrites);
        assertTrue(odometry.locked);
        assertFalse(odometry.stopped);

        // 电压读回未确认时，普通驾驶保留，响应试验不能用这份配置。
        drive.stop();
        io.stale = false;
        io.verified = false;
        drive.readInputs();

        assertFalse(drive.closedLoopFeedbackReady(Timer.getTimestamp(), false));

        drive.runVelocity(speed);
        assertEquals(4, odometry.velocityWrites);
      }

      // 反馈已恢复，锁存的故障仍禁止运动和响应试验。
      io.stale = false;
      io.verified = true;
      io.fault = true;
      drive.readInputs();
      drive.publishState();
      int writes = odometry.velocityWrites;

      assertFalse(drive.closedLoopFeedbackReady(Timer.getTimestamp(), false));

      drive.runVelocity(speed);
      drive.pointModules(Rotation2d.ZERO);
      drive.stopWithX();

      assertEquals(writes, odometry.velocityWrites);
      assertFalse(odometry.locked);
      assertTrue(odometry.stopped);
    }
  }

  @Test
  void allEightModesMustMatchWithFocFallbackOnlyForVoltage() {
    for (var drive : ClosedLoopOutputType.values()) {
      for (var steer : ClosedLoopOutputType.values()) {
        var choice = new DriveControl(drive, steer, null, null);
        var inputs = new DriveIOInputs();
        inputs.setupVerified = true;
        inputs.moduleVelocities = new SwerveModuleVelocity[4];
        Arrays.setAll(inputs.moduleVelocities, i -> new SwerveModuleVelocity(0, Rotation2d.ZERO));
        Arrays.fill(inputs.feedbackStatus, "OK");
        Arrays.fill(inputs.feedbackFrequencyHz, 100);
        Arrays.fill(inputs.feedbackTimestampSeconds, 1);
        Arrays.fill(inputs.controlMode, 0, 4, "Velocity" + drive.name());
        Arrays.fill(inputs.controlMode, 4, 8, "Position" + steer.name());

        assertTrue(inputs.closedLoopReady(1, choice, true));

        if (drive == Voltage) {
          inputs.controlMode[0] = "VelocityVoltageFOC";
        }

        if (steer == Voltage) {
          inputs.controlMode[7] = "PositionVoltageFOC";
        }

        assertTrue(inputs.closedLoopReady(1, choice, true));

        inputs.controlMode[3] = "Position" + steer.name();
        assertFalse(inputs.closedLoopReady(1, choice, true));

        inputs.controlMode[3] = "Velocity" + drive.name();
        inputs.controlMode[4] = "DisabledOutput";

        assertTrue(inputs.closedLoopReady(1, choice, false));
        assertFalse(inputs.closedLoopReady(1, choice, true));

        Arrays.fill(inputs.controlMode, 0, 4, "VelocityVoltageFOC");
        Arrays.fill(inputs.controlMode, 4, 8, "PositionVoltageFOC");

        assertEquals(drive == Voltage && steer == Voltage, inputs.closedLoopReady(1, choice, true));

        // 只有模式的值有切换宽限，缺设备反馈时始终拒绝。
        inputs.controlMode = Arrays.copyOf(inputs.controlMode, 7);

        assertFalse(inputs.closedLoopReady(1, choice, false));
        assertFalse(inputs.closedLoopReady(1, choice, true));
      }
    }
  }

  @Test
  void onlyTheFirstReadTimeoutGetsOneRetry() {
    for (var replies :
        List.of(
            List.of(StatusCode.OK),
            List.of(StatusCode.ConfigFailed),
            List.of(StatusCode.RxTimeout, StatusCode.OK),
            List.of(StatusCode.RxTimeout, StatusCode.ConfigFailed),
            List.of(StatusCode.RxTimeout, StatusCode.RxTimeout))) {
      var remaining = new ArrayDeque<>(replies);

      assertEquals(replies.getLast(), DriveIOPhoenix.refreshConfiguration(remaining::removeFirst));
      assertTrue(remaining.isEmpty());
    }
  }

  @Test
  void currentRequiresLicenseOutputReadbackAndBothPeaks() {
    var control = new DriveControl(TorqueCurrentFOC, Voltage, fixture(Mode.SIM, Axis.DRIVE), null);
    var requested =
        DriveAssembly.modules(Mode.SIM, choose(DriveConfig.combatA(), control))[0].DriveMotorGains;
    var read = new TalonFXConfiguration();
    read.Slot0 = requested.clone();
    read.TorqueCurrent.withPeakForwardTorqueCurrent(60).withPeakReverseTorqueCurrent(-60);
    BooleanSupplier readbackMatches =
        () ->
            DriveIOPhoenix.checkMotorSetup(
                control, 0, TorqueCurrentFOC, requested, true, StatusCode.OK, read);

    assertTrue(readbackMatches.getAsBoolean());
    assertThrows(
        IllegalStateException.class,
        () ->
            DriveIOPhoenix.checkMotorSetup(
                control, 0, TorqueCurrentFOC, requested, false, StatusCode.OK, read));
    assertThrows(
        IllegalStateException.class,
        () ->
            DriveIOPhoenix.checkMotorSetup(
                control, 0, Voltage, requested, true, StatusCode.OK, read));
    assertThrows(
        IllegalStateException.class,
        () ->
            DriveIOPhoenix.checkMotorSetup(
                control, 0, TorqueCurrentFOC, requested, true, StatusCode.RxTimeout, null));

    read.TorqueCurrent.PeakReverseTorqueCurrent = -55;
    var failure = assertThrows(IllegalStateException.class, readbackMatches::getAsBoolean);

    assertTrue(failure.getMessage().contains("peakA=60.0/-55.0"));

    read.TorqueCurrent.withPeakReverseTorqueCurrent(-60).withPeakForwardTorqueCurrent(55);
    assertThrows(IllegalStateException.class, readbackMatches::getAsBoolean);
  }

  @Test
  void matchingDeviceAndWrongModuleCopyCannotOverrideApprovedGains() {
    var control = new DriveControl(Voltage, TorqueCurrentFOC, null, fixture(Mode.SIM, Axis.STEER));
    var requested =
        DriveAssembly.modules(Mode.SIM, choose(DriveConfig.combatA(), control))[0].SteerMotorGains;
    var read = new TalonFXConfiguration();

    read.TorqueCurrent.withPeakForwardTorqueCurrent(20).withPeakReverseTorqueCurrent(-20);
    read.Slot0 = requested.clone();
    read.Slot0.kD += .0005;
    BooleanSupplier readbackMatches =
        () ->
            DriveIOPhoenix.checkMotorSetup(
                control, 4, TorqueCurrentFOC, requested, true, StatusCode.OK, read);

    assertTrue(readbackMatches.getAsBoolean());

    read.Slot0.kP = Double.NaN;
    assertThrows(IllegalStateException.class, readbackMatches::getAsBoolean);

    read.Slot0 = requested.clone();
    requested.kP = 777;
    var wrongCopy = assertThrows(IllegalStateException.class, readbackMatches::getAsBoolean);

    assertTrue(wrongCopy.getMessage().contains("下发副本"));
    assertTrue(wrongCopy.getMessage().contains("P=2.0"));

    read.Slot0.kP = requested.kP;
    var wrongBoth = assertThrows(IllegalStateException.class, readbackMatches::getAsBoolean);

    assertTrue(wrongBoth.getMessage().contains("核准参数"));
    assertTrue(wrongBoth.getMessage().contains("P=777.0"));

    requested.kP = 2;
    requested.StaticFeedforwardSign = StaticFeedforwardSignValue.UseClosedLoopSign;
    read.Slot0 = requested.clone();

    assertThrows(IllegalStateException.class, readbackMatches::getAsBoolean);
  }

  @Test
  void unapprovedTermsCannotPassEvenWhenModuleAndDeviceMatch() {
    var control = new DriveControl(TorqueCurrentFOC, Voltage, fixture(Mode.SIM, Axis.DRIVE), null);
    var slot =
        DriveAssembly.modules(Mode.SIM, choose(DriveConfig.combatA(), control))[0].DriveMotorGains;
    var read = new TalonFXConfiguration();

    read.TorqueCurrent.withPeakForwardTorqueCurrent(60).withPeakReverseTorqueCurrent(-60);

    for (var wrong :
        List.of(slot.clone().withKI(.1), slot.clone().withKA(.1), slot.clone().withKG(.1))) {
      read.Slot0 = wrong.clone();
      assertThrows(
          IllegalStateException.class,
          () ->
              DriveIOPhoenix.checkMotorSetup(
                  control, 0, TorqueCurrentFOC, wrong, true, StatusCode.OK, read));
    }

    // 读回值与核准值相差 0.0016，只比较相邻的两个 0.0008 会误放行。
    var copy = slot.clone().withKP(1.0008);
    read.Slot0 = slot.clone().withKP(1.0016);

    assertThrows(
        IllegalStateException.class,
        () ->
            DriveIOPhoenix.checkMotorSetup(
                control, 0, TorqueCurrentFOC, copy, true, StatusCode.OK, read));
  }

  @ParameterizedTest
  @CsvSource({"TorqueCurrentFOC, Voltage, 4", "Voltage, TorqueCurrentFOC, 0"})
  void currentOnEitherAxisRequiresConfirmedVoltageOnTheOther(
      ClosedLoopOutputType drive, ClosedLoopOutputType steer, int voltageMotor) {
    var control =
        new DriveControl(
            drive, steer, fixture(Mode.SIM, Axis.DRIVE), fixture(Mode.SIM, Axis.STEER));
    var requested = new Slot0Configs();
    var read = new TalonFXConfiguration();

    assertTrue(
        DriveIOPhoenix.checkMotorSetup(
            control, voltageMotor, Voltage, requested, false, StatusCode.OK, read));

    var timeout =
        assertThrows(
            IllegalStateException.class,
            () ->
                DriveIOPhoenix.checkMotorSetup(
                    control, voltageMotor, Voltage, requested, false, StatusCode.RxTimeout, null));
    assertTrue(timeout.getMessage().contains("RxTimeout"));

    read.Slot0.kD = 5;
    var wrong =
        assertThrows(
            IllegalStateException.class,
            () ->
                DriveIOPhoenix.checkMotorSetup(
                    control, voltageMotor, Voltage, requested, false, StatusCode.OK, read));

    assertTrue(wrong.getMessage().contains("D=5.0"));
  }

  @Test
  void voltageSetupRequiresReadbackButDoesNotRequirePro() {
    var control = DriveConfig.combatA().control();
    var read = new TalonFXConfiguration();
    var requested = new Slot0Configs();

    assertTrue(
        DriveIOPhoenix.checkMotorSetup(control, 0, Voltage, requested, false, StatusCode.OK, read));
    assertEquals("OK", DriveIOPhoenix.setupResult(true, StatusCode.OK, read));
    assertFalse(
        DriveIOPhoenix.checkMotorSetup(
            control, 0, Voltage, requested, false, StatusCode.RxTimeout, null));
    assertEquals("RxTimeout", DriveIOPhoenix.setupResult(false, StatusCode.RxTimeout, null));

    read.Slot0.kV = 1;

    assertFalse(
        DriveIOPhoenix.checkMotorSetup(control, 0, Voltage, requested, false, StatusCode.OK, read));
    assertTrue(DriveIOPhoenix.setupResult(false, StatusCode.OK, read).contains("V=1.0"));
  }
}
