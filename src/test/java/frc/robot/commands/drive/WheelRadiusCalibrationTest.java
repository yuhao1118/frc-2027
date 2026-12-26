// 在真实调度器里逐拍注入行走、转向与航向的原始批次。
// 单独统计发给 IO 的运动请求，避免仅检查最终停车而漏掉故障拍的输出。
package frc.robot.commands.drive;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.Constants;
import frc.robot.robotstate.PoseState;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.DriveConfig;
import frc.robot.subsystems.drive.DriveIO;
import frc.robot.support.FakeDriveIO;
import java.util.Arrays;
import java.util.List;
import java.util.function.Consumer;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.command3.Scheduler;
import org.wpilib.driverstation.internal.DriverStationBackend;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.SimHooks;
import org.wpilib.system.Timer;

class WheelRadiusCalibrationTest {
  private static final class Sensors implements DriveIO {
    final FakeDriveIO odometry = new FakeDriveIO();
    Consumer<DriveIOInputs> change = in -> {};
    double turns;
    double angle;

    @Override
    public void updateInputs(DriveIOInputs in) {
      odometry.updateInputs(in);
      in.rawHeading = Rotation2d.fromRadians(angle);
      in.sampleYawRadians[0] = in.rawHeading.getRadians();
      in.sampleRawValid = new boolean[] {true};
      in.sampleDriveRotorRotations = new double[4];
      Arrays.fill(in.sampleDriveRotorRotations, turns);
      in.sampleSteerRotations = new double[4];
      in.sampleSignalTimestamps = new double[9];
      Arrays.fill(in.sampleSignalTimestamps, in.timestampSeconds);
      change.accept(in);
    }

    @Override
    public void setModuleTargets(SwerveModuleVelocity[] targets, double[] x, double[] y) {
      odometry.setModuleTargets(targets, x, y);
    }

    @Override
    public void stop() {
      odometry.stop();
    }
  }

  private final Sensors sensors = new Sensors();
  private final Scheduler scheduler = Scheduler.getDefault();
  private final PoseState pose = new PoseState(Timer::getTimestamp);
  private Drive drive;
  private WheelRadiusCalibration command;

  @BeforeAll
  static void hal() {
    assertTrue(HAL.initialize());
    DriverStationBackend.observeUserProgramStarting();
  }

  @BeforeEach
  void setUp() {
    SimHooks.pauseTiming();
    scheduler.cancelAll();
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setRobotMode(RobotMode.UTILITY);
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();
    drive = new Drive(sensors, DriveConfig.combatA(), () -> false, Timer::getTimestamp, pose);
    command = new WheelRadiusCalibration(drive, pose, Timer::getTimestamp);
    tick();
  }

  @AfterEach
  void close() {
    scheduler.cancelAll();
    drive.close();
    DriverStationSim.setEnabled(false);
    DriverStationSim.notifyNewData();
    SimHooks.resumeTiming();
  }

  private void tick() {
    SimHooks.stepTiming(Constants.LOOP_PERIOD_SECONDS);
    drive.readInputs();
    drive.publishState();
    drive.stopIfUnhealthy();
    scheduler.run();
  }

  @Test
  void missingSampleMidTurnStopsBeforeIssuingAnotherRequest() {
    scheduler.schedule(command);
    tick();
    assertTrue(scheduler.isRunning(command));
    int writes = sensors.odometry.velocityWrites;
    sensors.change = in -> in.sampleRawValid[0] = false;
    tick();
    assertTrue(pose.healthy());
    assertFalse(scheduler.isRunning(command));
    assertTrue(sensors.odometry.stopped);
    assertEquals(writes, sensors.odometry.velocityWrites);
    assertEquals("FAULT", command.result());
    assertEquals(0, command.radiusMeters().length);
  }

  private void turn(int step) {
    sensors.angle = Math.atan2(Math.sin(step * 1.6), Math.cos(step * 1.6));
    sensors.turns = step * 12;
    tick();
  }

  private void start() {
    sensors.change = in -> {};
    sensors.turns = 0;
    sensors.angle = 0;
    scheduler.schedule(command);
    tick();
    assertEquals("RUNNING", command.result());
    assertEquals(0, command.radiusMeters().length);
  }

  @Test
  void malformedRawDataCannotStartOrCompleteEvenWithGoodOdometry() {
    var corruptions =
        List.<Consumer<DriveIO.DriveIOInputs>>of(
            in -> in.sampleRawValid = new boolean[0],
            in -> in.sampleRawValid = new boolean[] {true, true},
            in -> in.sampleDriveRotorRotations = new double[0],
            in -> in.sampleSteerRotations = new double[3],
            in -> in.sampleSignalTimestamps = new double[8],
            in -> in.sampleDriveRotorRotations[2] = Double.NaN,
            in -> in.sampleSteerRotations[3] = Double.POSITIVE_INFINITY,
            in -> in.sampleSignalTimestamps[7] -= .016,
            in -> in.sampleSignalTimestamps[8] = Double.NaN,
            in -> in.sampleYawRadians[0] = Double.NaN,
            in -> in.sampleRawValid[0] = false);
    for (var change : corruptions) {
      for (var phase : new int[] {0, 2, 8}) {
        if (phase == 0) scheduler.schedule(command);
        else {
          start();
          for (int i = 1; i < phase; i++) turn(i);
          assertEquals(4, command.radiusMeters().length);
        }
        int writes = sensors.odometry.velocityWrites;
        sensors.change = change;
        turn(phase);
        assertFalse(scheduler.isRunning(command));
        assertTrue(sensors.odometry.stopped);
        assertEquals(writes, sensors.odometry.velocityWrites);
        assertEquals("FAULT", command.result());
        assertEquals(0, command.radiusMeters().length);
      }
    }
  }

  @Test
  void frozenBatchOrStaleClockNeverGeneratesASecondTurnRequest() {
    start();
    int written = sensors.odometry.velocityWrites;
    double previous = Timer.getTimestamp();
    sensors.change =
        in -> {
          in.sampleTimestamps[0] = previous;
          Arrays.fill(in.sampleSignalTimestamps, previous);
        };
    tick();
    assertEquals("FAULT", command.result());
    assertEquals(written, sensors.odometry.velocityWrites);
    assertTrue(sensors.odometry.stopped);
    sensors.change =
        in -> {
          in.sampleTimestamps[0] -= .2;
          Arrays.fill(in.sampleSignalTimestamps, in.sampleTimestamps[0]);
        };
    scheduler.schedule(command);
    tick();
    assertEquals("FAULT", command.result());
    assertEquals(written, sensors.odometry.velocityWrites);
  }

  @Test
  void onlyFourMovingWheelsCanFinishAcrossWrappedHeading() {
    for (int direction : new int[] {1, -1}) {
      start();
      for (int i = 1; i <= 8; i++) turn(direction * i);
      assertEquals("COMPLETE", command.result());
      assertFalse(scheduler.isRunning(command));
      assertTrue(sensors.odometry.stopped);
      for (int i = 0; i < 4; i++) {
        var model = drive.driveModel();
        double radius =
            1.6 * model.locations().get(i).getNorm() * model.driveRatio() / (12 * 2 * Math.PI);
        assertEquals(radius, command.radiusMeters()[i], 1e-9);
      }
    }
    start();
    sensors.change = in -> in.sampleDriveRotorRotations[3] = 0;
    for (int i = 1; i <= 8; i++) turn(i);
    assertEquals("FAULT", command.result());
    assertTrue(sensors.odometry.stopped);
    assertEquals(0, command.radiusMeters().length);
  }

  @Test
  void cancellationAndTimeoutClearPartialMeasurements() {
    start();
    turn(1);
    assertEquals(4, command.radiusMeters().length);
    scheduler.cancel(command);
    tick();
    assertEquals("CANCELLED", command.result());
    assertTrue(sensors.odometry.stopped);
    assertEquals(0, command.radiusMeters().length);
    start();
    turn(1);
    for (int i = 0; i < 3001 && scheduler.isRunning(command); i++) tick();
    assertEquals("TIMEOUT", command.result());
    assertTrue(sensors.odometry.stopped);
    assertEquals(0, command.radiusMeters().length);
  }
}
