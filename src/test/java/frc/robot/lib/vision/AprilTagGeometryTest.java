// 跨布局、跨安装位置检查反推关系、标签合法性与误差模型。
// 测试不引用本队配置、赛题、相机 SDK 或日志。
package frc.robot.lib.vision;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.lib.vision.AprilTagSolution.HeadingSource;
import java.util.List;
import java.util.Set;
import org.junit.jupiter.api.Tag;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;

class AprilTagGeometryTest {
  @Tag("vision")
  @Test
  void reconstructsRobotFromBothMounts() {
    var robot = new Pose3d(3, 2, 0, new Rotation3d(0, 0, .6));

    for (var tag :
        List.of(
            new Pose3d(5, 1, 1, Rotation3d.ZERO), new Pose3d(0, 3, .8, new Rotation3d(0, .3, 1)))) {
      for (var mount :
          List.of(
              new Transform3d(.3, .2, .4, new Rotation3d(0, .1, .5)),
              new Transform3d(-.2, -.15, .6, new Rotation3d(0, 0, Math.PI)))) {
        var cameraToTag = new Transform3d(robot.transformBy(mount), tag);
        assertEquals(robot, AprilTagGeometry.robotPose(tag, cameraToTag, mount));
      }
    }
  }

  @Test
  void pixelCornersCanBeClockwiseOrCounterclockwise() {
    assertTrue(
        AprilTagGeometry.formsQuadrilateral(new double[][] {{0, 0}, {4, 0}, {3, 2}, {1, 2}}));
    assertTrue(
        AprilTagGeometry.formsQuadrilateral(new double[][] {{0, 0}, {1, 2}, {3, 2}, {4, 0}}));
    assertFalse(
        AprilTagGeometry.formsQuadrilateral(new double[][] {{0, 0}, {1, 0}, {2, 0}, {0, 1}}));
    assertFalse(AprilTagGeometry.formsQuadrilateral(new double[][] {{0, 0}, {1, 0}, null, {0, 1}}));
    assertFalse(AprilTagGeometry.formsQuadrilateral(null));
  }

  @Test
  void rejectsMissingUnknownAndRepeatedTags() {
    var ids = Set.of(1, 2);

    assertTrue(AprilTagGeometry.validTags(ids, new int[] {2, 1}));
    assertFalse(AprilTagGeometry.validTags(ids, new int[0]));
    assertFalse(AprilTagGeometry.validTags(ids, new int[] {3}));
    assertFalse(AprilTagGeometry.validTags(ids, new int[] {2, 2}));
    assertFalse(AprilTagGeometry.isFinite(new Pose3d(Double.NaN, 0, 0, Rotation3d.ZERO)));
  }

  @Tag("vision")
  @Test
  void noiseUsesCameraCoefficientsDistanceAndActualTagCount() {
    var noise = new AprilTagNoise(.05, .03, .15, .05);
    var close = AprilTagSolution.solved(Pose3d.ZERO, 1, .1, 0, HeadingSource.SINGLE_TAG);
    var far = AprilTagSolution.solved(Pose3d.ZERO, 2, 2, -1, HeadingSource.MULTI_TAG);

    assertEquals(.03, noise.xyStdDev(close));
    assertEquals(.05, noise.yawStdDev(close));
    assertEquals(.1, noise.xyStdDev(far), 1e-9);
    assertEquals(.3, noise.yawStdDev(far), 1e-9);
    assertEquals(.2, new AprilTagNoise(.1, .01, .1, .01).xyStdDev(far), 1e-9);
    assertThrows(IllegalArgumentException.class, () -> new AprilTagNoise(0, .01, .1, .01));
  }

  @Tag("vision")
  @Test
  void capsOnlyNearLowAmbiguitySingleTagTranslation() {
    var noise = new AprilTagNoise(.05, .03, .15, .05);
    var assisted = AprilTagSolution.solved(Pose3d.ZERO, 1, 3, .10, HeadingSource.ASSISTED);
    var single = AprilTagSolution.solved(Pose3d.ZERO, 1, 2, 0, HeadingSource.SINGLE_TAG);
    var distant = AprilTagSolution.solved(Pose3d.ZERO, 1, 3.1, .05, HeadingSource.ASSISTED);
    var ambiguous = AprilTagSolution.solved(Pose3d.ZERO, 1, 2, .11, HeadingSource.SINGLE_TAG);
    var unknown = AprilTagSolution.solved(Pose3d.ZERO, 1, 2, -1, HeadingSource.ASSISTED);
    var multi = AprilTagSolution.solved(Pose3d.ZERO, 2, 2, 0, HeadingSource.MULTI_TAG);

    assertEquals(.04, noise.xyStdDev(assisted));
    assertEquals(.04, noise.xyStdDev(single));
    assertEquals(.06, new AprilTagNoise(.05, .06, .15, .05).xyStdDev(assisted));
    assertEquals(.6, noise.yawStdDev(single), 1e-9);
    assertEquals(.4805, noise.xyStdDev(distant), 1e-9);
    assertEquals(.2, noise.xyStdDev(ambiguous), 1e-9);
    assertEquals(.2, noise.xyStdDev(unknown), 1e-9);
    assertEquals(.1, noise.xyStdDev(multi), 1e-9);
  }
}
