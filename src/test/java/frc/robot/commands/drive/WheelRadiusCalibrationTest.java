// 在真实调度器里逐拍注入行走、转向与航向的原始批次。
// 单独统计发给 IO 的运动请求，避免仅检查最终停车而漏掉故障拍的输出。
package frc.robot.commands.drive;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.subsystems.drive.DriveIO.DriveIOInputs;
import java.util.Arrays;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Tag;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.system.Timer;

class WheelRadiusCalibrationTest extends DriveUtilityFixture {
  private WheelRadiusCalibration command;
  private double turns;
  private double angle;
  private final Sensors sensors =
      new Sensors() {
        @Override
        void sample(DriveIOInputs in) {
          in.rawHeading = Rotation2d.fromRadians(angle);
          in.sampleYawRadians[0] = in.rawHeading.getRadians();
          in.sampleRawValid = new boolean[] {true};
          in.sampleDriveRotorRotations = new double[4];
          Arrays.fill(in.sampleDriveRotorRotations, turns);
          in.sampleSteerRotations = new double[4];
          in.sampleSignalTimestamps = new double[9];
          Arrays.fill(in.sampleSignalTimestamps, in.timestampSeconds);
        }
      };

  @BeforeEach
  void setUp() {
    startUtility(sensors);
    command = new WheelRadiusCalibration(drive, pose, Timer::getTimestamp);
  }

  private void turn(int step) {
    angle = Math.atan2(Math.sin(step * 1.6), Math.cos(step * 1.6));
    turns = step * 12;
    tick();
  }

  private void start() {
    sensors.change = in -> {};
    turns = 0;
    angle = 0;
    scheduler.schedule(command);
    tick();

    assertEquals("RUNNING", command.result());
    assertEquals(0, command.radiusMeters().length);
  }

  @Test
  void missingRawSignalPreventsCalibrationButNotOdometry() {
    scheduler.schedule(command);
    sensors.change = in -> in.sampleRawValid[0] = false;
    assertFaultBeforeTurn(0);
    assertTrue(pose.healthy());

    // 空批不影响刚更新的里程计，但不能拿上一拍的轮径读数继续转。
    start();
    sensors.change =
        in -> {
          in.sampleTimestamps = new double[0];
          in.sampleValid = new boolean[0];
          in.sampleRawValid = new boolean[0];
          in.sampleYawRadians = new double[0];
          in.sampleAnglesRadians = new double[0];
          in.sampleDistancesMeters = new double[0];
          in.sampleDriveRotorRotations = new double[0];
          in.sampleSteerRotations = new double[0];
          in.sampleSignalTimestamps = new double[0];
        };
    assertFaultBeforeTurn(1);
    assertTrue(pose.healthy());
  }

  @Test
  void lostSampleClearsPartialRadiusEvenOnTheLastTurn() {
    for (int step : new int[] {2, 8}) {
      start();

      for (int i = 1; i < step; i++) {
        turn(i);
      }

      assertEquals(4, command.radiusMeters().length);

      sensors.change = in -> in.sampleRawValid[0] = false;

      assertFaultBeforeTurn(step);
      assertTrue(pose.healthy());
    }
  }

  private void assertFaultBeforeTurn(int step) {
    int writes = sensors.odometry.velocityWrites;
    turn(step);

    assertFalse(scheduler.isRunning(command));
    assertTrue(sensors.odometry.stopped);
    assertEquals(writes, sensors.odometry.velocityWrites);
    assertEquals("FAULT", command.result());
    assertEquals(0, command.radiusMeters().length);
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

  @Tag("drive")
  @Test
  void onlyFourMovingWheelsCanFinishAcrossWrappedHeading() {
    for (int direction : new int[] {1, -1}) {
      start();

      for (int i = 1; i <= 8; i++) {
        turn(direction * i);
      }

      assertEquals("COMPLETE", command.result());
      assertFalse(scheduler.isRunning(command));
      assertTrue(sensors.odometry.stopped);

      for (int i = 0; i < 4; i++) {
        var model = drive.driveModel();
        double radius =
            1.6
                * model.locations().get(i).getNorm()
                * model.module().driveRatio()
                / (12 * 2 * Math.PI);

        assertEquals(radius, command.radiusMeters()[i], 1e-9);
      }
    }

    start();
    sensors.change = in -> in.sampleDriveRotorRotations[3] = 0;

    for (int i = 1; i <= 8; i++) {
      turn(i);
    }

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

    for (int i = 0; i < 3001 && scheduler.isRunning(command); i++) {
      tick();
    }

    assertEquals("TIMEOUT", command.result());
    assertTrue(sensors.odometry.stopped);
    assertEquals(0, command.radiusMeters().length);
  }
}
