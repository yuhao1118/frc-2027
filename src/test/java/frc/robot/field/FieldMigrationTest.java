// 以同一个 2026 焊接场地的两份官方布局演练原点迁移。
// 第二套坐标只在本测试中出现，不修改生产 Field、相机或 Choreo 的全局配置。
package frc.robot.field;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.pathplanning.TrajectoryRepository;
import java.io.IOException;
import java.util.List;
import org.junit.jupiter.api.Test;
import org.wpilib.fields.Field;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;

class FieldMigrationTest {
  private final Field corner = FieldAssembly.create();
  private final Pose2d center =
      new Pose2d(corner.getFieldLength() / 2, corner.getFieldWidth() / 2, Rotation2d.PI);

  @Test
  void sameFieldAndIdsCannotProveFrameCompatibility() throws IOException {
    // allwpilib c656bb8 的原始文件，出处与许可见本任务调研。
    var upstream = Field.loadFromResource("/field/2026-rebuilt-welded.json");
    assertEquals(corner.getFieldLength(), upstream.getFieldLength());
    assertEquals(corner.getFieldWidth(), upstream.getFieldWidth());
    assertEquals(32, upstream.getTags().size());
    assertEquals(FieldGeometry.tagIds(corner), FieldGeometry.tagIds(upstream));
    assertEquals(corner.getOrigin(), upstream.getOrigin());
    assertThrows(IllegalStateException.class, () -> FieldAssembly.requireBlueCorner(upstream));

    var origin = new Pose3d(center);
    for (var tag : corner.getTags()) {
      var expected = upstream.getTagPose(tag.getID()).orElseThrow();
      var actual = tag.getPose().relativeTo(origin);
      assertEquals(expected.getTranslation(), actual.getTranslation(), "标签 " + tag.getID());
      assertEquals(expected.getRotation(), actual.getRotation(), "标签 " + tag.getID());
    }
  }

  @Test
  void rejectDifferentDimensionsEvenWhenAllTagsFit() {
    // 只改独立副本，不动共享配置。
    var wider = FieldAssembly.create();
    wider.width += .1;
    assertThrows(IllegalStateException.class, () -> FieldAssembly.requireBlueCorner(wider));
  }

  @Test
  void deployedRoutesKeepRobotMotionWhenChangingOrigin() {
    assertTrue(HAL.initialize());
    var routes = new TrajectoryRepository();
    for (String name : List.of("straight", "arc")) {
      var blue = routes.load(name).orElseThrow();
      var red = FieldTransforms.forAlliance(blue, true);
      assertFalse(blue.samples().isEmpty());
      assertEquals(blue.samples().size(), red.samples().size());
      for (int i = 0; i < blue.samples().size(); i++) {
        var original = blue.samples().get(i);
        var opposite = red.samples().get(i);
        var a = original.getPose().relativeTo(center);
        var b = opposite.getPose().relativeTo(center);
        // 2026 在场心坐标里换边只需旋转。WPILib 与 Choreo 的场宽差 0.2 mm。
        assertTrue(a.getX() > 0 && b.getX() < 0);
        assertEquals(-a.getX(), b.getX(), .001);
        assertEquals(-a.getY(), b.getY(), .001);
        assertEquals(a.getRotation().plus(Rotation2d.PI), b.getRotation());
        for (var sample : List.of(original, opposite)) {
          var pose = sample.getPose();
          var converted = pose.relativeTo(center);
          assertTrue(Math.abs(converted.getX()) <= corner.getFieldLength() / 2);
          assertTrue(Math.abs(converted.getY()) <= corner.getFieldWidth() / 2);
          var before = sample.getChassisSpeeds().toRobotRelative(pose.getRotation());
          var velocity = new ChassisVelocities(-sample.vx, -sample.vy, sample.omega);
          var after = velocity.toRobotRelative(converted.getRotation());
          assertEquals(before.vx, after.vx, 1e-9);
          assertEquals(before.vy, after.vy, 1e-9);
          assertEquals(before.omega, after.omega, 1e-9);
        }
      }
    }
  }

  @Test
  void approachOffsetStaysInTargetsLocalFrame() {
    for (boolean red : new boolean[] {false, true}) {
      var goal = FieldTransforms.alignmentPose(red);
      var start = FieldTransforms.forAlliance(new Pose2d(1, 3, Rotation2d.ZERO), red);
      var approach =
          FieldTransforms.firstTarget(start, goal, FieldConstants.PRACTICE_APPROACH_METERS);
      assertNotEquals(goal, approach);
      assertEquals(
          approach.relativeTo(center),
          FieldTransforms.firstTarget(
              start.relativeTo(center),
              goal.relativeTo(center),
              FieldConstants.PRACTICE_APPROACH_METERS));
    }
  }
}
