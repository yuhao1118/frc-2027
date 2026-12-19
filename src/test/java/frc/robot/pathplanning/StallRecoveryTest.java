// 用可控的观测顺序检验受阻判定、重试边界和同一段的重试次数。
// 真实轨迹推进和停车另由跟随器及整车场景验证。
package frc.robot.pathplanning;

import static org.junit.jupiter.api.Assertions.*;

import choreo.trajectory.SwerveSample;
import frc.robot.pathplanning.GatedTrajectoryFollower.Recovery;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;

class StallRecoveryTest {
  private static final ChassisVelocities STILL = new ChassisVelocities();
  private static final ChassisVelocities DRIVE = new ChassisVelocities(1, 0, 0);
  private final StallRecovery recovery = new StallRecovery();

  private static SwerveSample reference(double speed, double omega) {
    return new SwerveSample(1, .3, 0, 0, speed, 0, omega, 0, 0, 0, new double[4], new double[4]);
  }

  private Recovery step(int tick, Pose2d pose, ChassisVelocities measured) {
    return recovery.update(.01 * tick, .01, pose, measured, reference(1, 0), DRIVE, true);
  }

  private void confirm() {
    for (int i = 0; i < 18; i++) assertEquals(Recovery.CHECKING, step(i, Pose2d.ZERO, STILL));
    assertEquals(Recovery.PAUSED, step(18, Pose2d.ZERO, STILL));
  }

  @Test
  void slowPathsTurningAndGateCorrectionAreExcluded() {
    for (int i = 0; i < 50; i++) {
      double now = .01 * i;
      assertEquals(
          Recovery.TRACKING,
          recovery.update(now, .01, Pose2d.ZERO, STILL, reference(.3, 0), DRIVE, true));
      assertEquals(
          Recovery.TRACKING,
          recovery.update(now, .01, Pose2d.ZERO, STILL, reference(0, 1), DRIVE, true));
      assertEquals(
          Recovery.TRACKING,
          recovery.update(now, .01, Pose2d.ZERO, STILL, reference(1, 0), STILL, true));
      assertEquals(
          Recovery.TRACKING,
          recovery.update(now, .01, Pose2d.ZERO, STILL, reference(1, 0), DRIVE, false));
      var opposite = new ChassisVelocities(-1, 0, 0);
      assertEquals(
          Recovery.TRACKING,
          recovery.update(now, .01, Pose2d.ZERO, STILL, reference(1, 0), opposite, true));
      assertEquals(Recovery.TRACKING, step(i, new Pose2d(.24, 0, Rotation2d.ZERO), STILL));
      assertEquals(Recovery.TRACKING, step(i, Pose2d.ZERO, new ChassisVelocities(0, .3, 0)));
    }
  }

  @Test
  void motionOrAMissingIntervalRestartsConfirmation() {
    for (int i = 0; i < 17; i++) step(i, Pose2d.ZERO, STILL);
    assertEquals(Recovery.TRACKING, step(17, Pose2d.ZERO, DRIVE));
    for (int i = 18; i < 35; i++) assertEquals(Recovery.CHECKING, step(i, Pose2d.ZERO, STILL));
    assertEquals(
        Recovery.TRACKING,
        recovery.update(.5, .16, Pose2d.ZERO, STILL, reference(1, 0), DRIVE, true));
    for (int i = 51; i < 68; i++) assertEquals(Recovery.CHECKING, step(i, Pose2d.ZERO, STILL));
    var moved = new Pose2d(.06, 0, Rotation2d.ZERO);
    for (int i = 68; i < 85; i++) assertEquals(Recovery.CHECKING, step(i, moved, STILL));
  }

  @Test
  void recoveryRequiresRealMotionAndSecondStallEndsTheSegment() {
    confirm();
    assertEquals(Recovery.PAUSED, step(32, Pose2d.ZERO, STILL));
    assertEquals(Recovery.RETRYING, step(34, Pose2d.ZERO, STILL));
    var nearby = new Pose2d(.24, 0, Rotation2d.ZERO);
    assertEquals(Recovery.RETRYING, step(82, nearby, STILL));
    assertEquals(Recovery.RESUMED, step(83, nearby, DRIVE));
    for (int i = 84; i <= 101; i++) assertEquals(Recovery.CHECKING, step(i, Pose2d.ZERO, STILL));
    assertEquals(Recovery.SECOND_STALL, step(103, Pose2d.ZERO, STILL));
  }

  @Test
  void creepingCannotExtendTheAbsoluteDeadline() {
    confirm();
    var partway = new Pose2d(.10, 0, Rotation2d.ZERO);
    for (int i = 34; i < 168; i++) assertEquals(Recovery.RETRYING, step(i, partway, STILL));
    assertEquals(Recovery.DEADLINE, step(168, partway, STILL));
  }

  @Test
  void noProgressStopsBeforeAbsoluteDeadline() {
    confirm();
    assertEquals(Recovery.RETRYING, step(82, Pose2d.ZERO, STILL));
    assertEquals(Recovery.NO_PROGRESS, step(84, Pose2d.ZERO, STILL));
  }

  @Test
  void redSideChecksProgressInFieldCoordinates() {
    var towardBlue =
        new SwerveSample(1, -.3, 0, Math.PI, -1, 0, 0, 0, 0, 0, new double[4], new double[4]);
    var reverse = new ChassisVelocities(-1, 0, 0);
    var start = new Pose2d(0, 0, Rotation2d.PI);
    for (int i = 0; i < 35; i++)
      recovery.update(i * .01, .01, start, STILL, towardBlue, reverse, true);
    assertEquals(-.45, recovery.retryVelocity(towardBlue, start).vx, 1e-6);
    var moved = new Pose2d(-.24, 0, Rotation2d.PI);
    // 车头朝向场地负 X，机器人向前才是在接近参考点。
    assertEquals(
        Recovery.RETRYING, recovery.update(.8, .01, moved, reverse, towardBlue, reverse, true));
    assertEquals(
        Recovery.RESUMED, recovery.update(.81, .01, moved, DRIVE, towardBlue, reverse, true));
  }

  @Test
  void noReversalOrRetryOutsideTheCorridor() {
    for (var unsafe :
        new Pose2d[] {
          new Pose2d(.32, 0, Rotation2d.ZERO),
          new Pose2d(0, .14, Rotation2d.ZERO),
          new Pose2d(-.35, 0, Rotation2d.ZERO),
          new Pose2d(0, 0, Rotation2d.fromDegrees(18))
        }) {
      var guard = new StallRecovery();
      for (int i = 0; i < 20; i++)
        guard.update(i * .01, .01, Pose2d.ZERO, STILL, reference(1, 0), DRIVE, true);
      assertEquals(
          Recovery.OUTSIDE_CORRIDOR,
          guard.update(.20, .01, unsafe, STILL, reference(1, 0), DRIVE, true));
    }
  }
}
