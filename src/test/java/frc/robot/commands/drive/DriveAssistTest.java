// 验证到点与朝向辅助的稳定到位、超时、接管及结束行为。
// 测试注入时钟和输入，保持控制与设备边界一致。
package frc.robot.commands.drive;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.config.robots.Profiles;
import frc.robot.controls.DriverControls.DriveRequest;
import frc.robot.field.FieldTransforms;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.DriveIOSim;
import java.util.concurrent.atomic.AtomicReference;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.*;

class DriveAssistTest {
  @BeforeAll
  static void hal() {
    assertTrue(HAL.initialize());
  }

  private static void tick(Drive drive, AtomicReference<Double> time) {
    time.set(time.get() + .01);
    drive.readInputs();
    drive.updateLocalization();
  }

  @Test
  void finishSettlesAgainstIndependentPhysicsAndTimeoutIsSeparateFromSuccess() {
    // 先验证可达目标稳定收敛，再用不可达目标区分超时与成功。
    var time = new AtomicReference<>(0.0);
    var p = Profiles.primary();
    var io = new DriveIOSim(p, time::get, 10);
    try (var drive = new Drive(io, p, time::get, () -> false)) {
      tick(drive, time);
      drive.resetPose(Pose2d.ZERO);
      var options =
          new DriveToPose.Options(
              DriveToPose.Completion.FINISH, 5, .05, Math.toRadians(2), .1, .15, .15, 2, 3, 10);
      var c =
          new DriveToPose(
              drive,
              () -> new Pose2d(1.5, .5, Rotation2d.fromDegrees(30)),
              options,
              time::get,
              () -> false);
      c.initialize();
      for (int i = 0; i < 500 && !c.isFinished(); i++) {
        tick(drive, time);
        c.execute();
      }
      assertEquals(DriveToPose.Result.SUCCESS, c.result());
      assertTrue(io.world().pose().getTranslation().getDistance(c.target().getTranslation()) < .05);
      assertTrue(
          Math.abs(io.world().pose().getRotation().minus(c.target().getRotation()).getDegrees())
              < 2);
      c.end(false);

      var impossible =
          new DriveToPose(
              drive,
              () -> new Pose2d(15, 6, Rotation2d.ZERO),
              DriveToPose.Options.settle(),
              time::get,
              () -> false);
      impossible.initialize();
      for (int i = 0; i < 110 && !impossible.isFinished(); i++) {
        tick(drive, time);
        impossible.execute();
      }
      assertEquals(DriveToPose.Result.TIMEOUT, impossible.result());
      assertFalse(impossible.atGoal());
    }
  }

  @Test
  void holdFreezesTargetRemainsActiveAndManualOverrideReleasesIt() {
    var time = new AtomicReference<>(0.0);
    var p = Profiles.primary();
    var io = new DriveIOSim(p, time::get, 11);
    var target = new AtomicReference<>(Pose2d.ZERO);
    var override = new AtomicReference<>(false);
    try (var drive = new Drive(io, p, time::get, () -> false)) {
      tick(drive, time);
      drive.resetPose(Pose2d.ZERO);
      var c =
          new DriveToPose(drive, target::get, DriveToPose.Options.held(), time::get, override::get);
      c.initialize();
      target.set(new Pose2d(4, 4, Rotation2d.PI));
      for (int i = 0; i < 100; i++) {
        tick(drive, time);
        c.execute();
      }
      assertEquals(Pose2d.ZERO, c.target());
      assertTrue(c.atGoal());
      assertFalse(c.isFinished());
      override.set(true);
      c.execute();
      assertTrue(c.isFinished());
      assertEquals(DriveToPose.Result.MANUAL_OVERRIDE, c.result());
    }
  }

  @Test
  void headingWrapsAndDriverTurningEndsAssist() {
    var time = new AtomicReference<>(0.0);
    var p = Profiles.primary();
    var io = new DriveIOSim(p, time::get, 12);
    var request =
        new AtomicReference<>(new DriveRequest(true, .3, 0, 0, false, false, Rotation2d.ZERO));
    try (var drive = new Drive(io, p, time::get, () -> false)) {
      tick(drive, time);
      drive.resetPose(new Pose2d(0, 0, Rotation2d.fromDegrees(179)));
      var command = new DriveWithHeading(drive, request::get, () -> Rotation2d.fromDegrees(-179));
      command.initialize();
      for (int i = 0; i < 100; i++) {
        tick(drive, time);
        command.execute();
      }
      assertFalse(command.isFinished());
      assertTrue(
          Math.abs(Rotation2d.fromDegrees(-179).minus(drive.getRotation()).getDegrees()) < 2);
      request.set(new DriveRequest(true, .3, 0, .3, false, false, Rotation2d.ZERO));
      command.execute();
      assertTrue(command.isFinished());
    }
  }

  @Test
  void allianceMirrorIsAnInvolutionAndSecondaryUsesItsOwnDriverLimit() {
    var pose = new Pose2d(2, 3, Rotation2d.fromDegrees(25));
    assertEquals(
        pose.getX(),
        FieldTransforms.mirror(FieldTransforms.mirror(pose, true, 16), true, 16).getX(),
        1e-9);
    var r = new DriveRequest(true, 1, 0, 0, true, false, Rotation2d.ZERO);
    assertEquals(
        3.5, DriverVelocity.robotRelative(r, Profiles.secondary(), Rotation2d.ZERO).vx, 1e-9);
  }
}
