// 检查一次启动、越界、超时和信号失效的退出拍。
// 用当前起步方向和相对位移驱动命令，不模拟电机内部回路。
package frc.robot.commands.drive;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.commands.drive.DriveResponse.Maneuver;
import frc.robot.field.FieldAssembly.Grid;
import frc.robot.field.FieldDefinition;
import frc.robot.field.NavigationFixture;
import frc.robot.subsystems.drive.DriveIO.DriveIOInputs;
import java.util.Arrays;
import java.util.List;
import java.util.function.Consumer;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Tag;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.EnumSource;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.system.Timer;

class DriveResponseTest extends DriveUtilityFixture {
  private final Sensors sensors =
      new Sensors() {
        @Override
        void sample(DriveIOInputs in) {
          in.setupVerified = true;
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
    drive.resetPose(new Pose2d(4, 2, Rotation2d.ZERO));
  }

  private DriveResponse start(Maneuver action) {
    return start(action, NavigationFixture.practice());
  }

  private DriveResponse start(Maneuver action, Grid grid) {
    var command = new DriveResponse(action, drive, pose, grid, Timer::getTimestamp);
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
    assertFeedbackFault(Maneuver.STEER, in -> in.setupVerified = false);
    assertFeedbackFault(Maneuver.STEER, in -> in.controlMode[5] = "DisabledOutput");
    assertFeedbackFault(Maneuver.FORWARD, in -> in.feedbackStatus[3] = "Missing");
    assertFeedbackFault(Maneuver.FORWARD, in -> in.feedbackFrequencyHz[1] = 50);
    assertFeedbackFault(Maneuver.REVERSE, in -> in.feedbackTimestampSeconds[31] -= .2);
    assertFeedbackFault(Maneuver.REVERSE, in -> in.moduleVelocities = new SwerveModuleVelocity[0]);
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

    drive.resetPose(new Pose2d(4, 2.25, Rotation2d.ZERO));
    tick();

    assertEquals("OUT_OF_BOUNDS", command.result());
    assertTrue(sensors.odometry.stopped);
    assertEquals(writes, sensors.odometry.velocityWrites);
  }

  @Test
  void noRunUpSpaceOrNonFiniteCurrentPreventsStart() {
    drive.resetPose(new Pose2d(6, 4, Rotation2d.ZERO));
    assertEquals("NOT_READY", start(Maneuver.FORWARD).result());

    drive.resetPose(new Pose2d(4, 2, Rotation2d.ZERO));
    var season = NavigationFixture.load(FieldDefinition.forWorld("2026", "").layoutId(), "2026");
    var wrong =
        NavigationFixture.load(FieldDefinition.forWorld("2026", "").layoutId(), "practice-v3");
    var shortCourse = NavigationFixture.load("practice-v3", "practice-v3", true);

    assertTrue(season.ready());
    assertTrue(shortCourse.ready());
    assertFalse(wrong.ready());

    for (var grid : List.of(season, shortCourse, wrong)) {
      assertEquals("NOT_READY", start(Maneuver.STEER, grid).result());
      assertTrue(sensors.odometry.stopped);
    }

    sensors.change = in -> in.torqueCurrentAmps[4] = Double.NaN;

    assertEquals("FEEDBACK_FAULT", start(Maneuver.REVERSE).result());
    assertEquals(0, sensors.odometry.velocityWrites);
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
