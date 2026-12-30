// 检查一次启动、越界、超时和信号失效的退出拍。
// 用当前起步方向和相对位移驱动命令，不模拟电机内部回路。
package frc.robot.commands.drive;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.commands.drive.DriveResponse.Maneuver;
import frc.robot.field.FieldNavigationGrid;
import frc.robot.field.NavigationFixture;
import frc.robot.subsystems.drive.DriveIO.DriveIOInputs;
import java.util.Arrays;
import java.util.function.Consumer;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Tag;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.CsvSource;
import org.junit.jupiter.params.provider.EnumSource;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.system.Timer;

class DriveResponseTest extends DriveUtilityFixture {
  private final Sensors sensors =
      new Sensors() {
        @Override
        void sample(DriveIOInputs in) {
          in.moduleVelocities = new SwerveModuleVelocity[4];
          Arrays.setAll(in.moduleVelocities, i -> new SwerveModuleVelocity(0, Rotation2d.ZERO));
          Arrays.fill(in.feedbackStatus, "OK");
          Arrays.fill(in.feedbackFrequencyHz, 100);
          Arrays.fill(in.feedbackTimestampSeconds, in.timestampSeconds);
          Arrays.fill(in.controlMode, 0, 4, "VelocityVoltageFOC");
          Arrays.fill(in.controlMode, 4, 8, "PositionVoltageFOC");
        }
      };

  @BeforeEach
  void setUp() {
    startUtility(sensors);
    drive.resetPose(new Pose2d(4.259, 2.0215, Rotation2d.PI));
  }

  private DriveResponse start(Maneuver action) {
    return start(action, NavigationFixture.practice());
  }

  private DriveResponse start(Maneuver action, FieldNavigationGrid grid) {
    var command = new DriveResponse(action, drive, pose, grid::isSegmentFree, Timer::getTimestamp);
    scheduler.schedule(command);
    tick();

    return command;
  }

  @ParameterizedTest
  @EnumSource(
      value = Maneuver.class,
      names = {"STEER", "FORWARD"})
  void cancelledAndTimedOutCommandsReleaseDrive(Maneuver action) {
    var command = start(action);
    assertEquals("RUNNING", command.result());

    scheduler.cancel(command);
    tick();

    assertEquals("CANCELLED", command.result());
    assertTrue(sensors.odometry.stopped);

    command = start(action);

    for (int i = 0; i < 1201 && scheduler.isRunning(command); i++) {
      tick();
    }

    assertEquals("TIMEOUT", command.result());
    assertTrue(sensors.odometry.stopped);
  }

  @Test
  void faultStopsBeforeAnyNewTarget() {
    // 反馈在定角和直行分流前检查。每个动作都要验证故障当拍没有新请求。
    assertFeedbackFault(Maneuver.STEER, in -> in.controlMode[5] = "DisabledOutput");
    assertFeedbackFault(Maneuver.FORWARD, in -> in.feedbackStatus[3] = "Missing");
    assertFeedbackFault(Maneuver.REVERSE, in -> in.feedbackTimestampSeconds[31] -= .2);
  }

  private void assertFeedbackFault(Maneuver action, Consumer<DriveIOInputs> invalid) {
    sensors.change = in -> {};
    var command = start(action);

    for (int i = 0; i < 15; i++) {
      tick();
    }

    assertEquals("RUNNING", command.result());

    int writes = sensors.odometry.velocityWrites;
    sensors.change = invalid;
    tick();

    assertEquals("FEEDBACK_FAULT", command.result());
    assertEquals(writes, sensors.odometry.velocityWrites);
    assertTrue(sensors.odometry.stopped);
  }

  @ParameterizedTest
  @EnumSource(
      value = Maneuver.class,
      names = {"STEER", "REVERSE"})
  void resetOrDriftOutsideLaneAborts(Maneuver action) {
    var command = start(action);
    int writes = sensors.odometry.velocityWrites;

    drive.resetPose(new Pose2d(4.259, 1.7715, Rotation2d.PI));
    tick();

    assertEquals("OUT_OF_BOUNDS", command.result());
    assertTrue(sensors.odometry.stopped);
    assertEquals(writes, sensors.odometry.velocityWrites);
  }

  @Test
  void blockedCorridorWrongMapOrBadFeedbackPreventsStart() {
    drive.resetPose(new Pose2d(2.259, .0215, Rotation2d.PI));
    assertEquals("NOT_READY", start(Maneuver.FORWARD).result());

    drive.resetPose(new Pose2d(4.25, 2.5, Rotation2d.PI));
    // 2024 中线空，左侧 15 cm 的平行线穿过障碍。
    var blocked = NavigationFixture.load("2024", "2024");
    assertTrue(blocked.ready());
    assertTrue(blocked.isSegmentFree(new Translation2d(4.4, 2.5), new Translation2d(1.9, 2.5)));
    assertFalse(blocked.isSegmentFree(new Translation2d(4.4, 2.35), new Translation2d(1.9, 2.35)));
    assertEquals("NOT_READY", start(Maneuver.FORWARD, blocked).result());
    assertTrue(sensors.odometry.stopped);

    var wrong = NavigationFixture.load("2026", "practice");
    assertFalse(wrong.ready());
    assertEquals("NOT_READY", start(Maneuver.STEER, wrong).result());
    assertTrue(sensors.odometry.stopped);

    sensors.change = in -> in.feedbackFrequencyHz[1] = 50;
    assertEquals("FEEDBACK_FAULT", start(Maneuver.FORWARD).result());

    sensors.change = in -> in.torqueCurrentAmps[4] = Double.NaN;

    assertEquals("FEEDBACK_FAULT", start(Maneuver.REVERSE).result());
    assertEquals(0, sensors.odometry.velocityWrites);
  }

  @ParameterizedTest
  @CsvSource({"2024, REVERSE", "2025, FORWARD", "2026, STEER", "2026, FORWARD"})
  void annualMapsAllowManeuversWithClearance(String year, Maneuver action) {
    // 用各场实有净空。2026 的支架截断了与训练场同一条走廊。
    var start =
        switch (year) {
          case "2024" -> new Pose2d(4.259, 2.0215, Rotation2d.PI);
          case "2025" -> new Pose2d(4.774, 2.526, Rotation2d.PI);
          case "2026" -> new Pose2d(2, 2.0215, Rotation2d.PI);
          default -> throw new IllegalArgumentException(year);
        };
    drive.resetPose(start);
    var command = start(action, NavigationFixture.load(year, year));
    assertEquals("RUNNING", command.result());
    scheduler.cancel(command);
    tick();
    assertTrue(sensors.odometry.stopped);
  }

  @Tag("drive")
  @Test
  void equivalentHalfTurnIsAcceptedButOneStuckCornerIsNot() {
    sensors.change =
        in -> in.moduleVelocities[3] = new SwerveModuleVelocity(0, Rotation2d.fromDegrees(-179));
    tick();

    assertTrue(drive.anglesSettled(Rotation2d.ZERO));

    sensors.change =
        in -> in.moduleVelocities[3] = new SwerveModuleVelocity(0, Rotation2d.fromDegrees(170));
    tick();

    assertFalse(drive.anglesSettled(Rotation2d.ZERO));
  }
}
