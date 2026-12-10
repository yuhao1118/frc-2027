// 在固定蓝方场地坐标中按联盟换边：红方目标取蓝方目标的换边副本。
// 命令冻结目标时只转换一次，定位坐标不会随联盟改变。
package frc.robot.field;

import choreo.trajectory.SwerveSample;
import choreo.trajectory.Trajectory;
import choreo.util.ChoreoAllianceFlipUtil;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Translation2d;

/** 固定蓝方坐标；换边由 Choreo 的联盟变换完成，轨迹、位姿和 reef 中心用同一个变换。 */
public final class FieldTransforms {
  private FieldTransforms() {}

  public static Pose2d alignmentPose(boolean red) {
    return forAlliance(FieldConstants.ALIGN_PRACTICE_POSE, red);
  }

  /** reef 中心：蓝方直接用常量，红方取蓝方坐标的换边副本。 */
  public static Translation2d reefCenter(boolean red) {
    return forAlliance(FieldConstants.BLUE_REEF_CENTER, red);
  }

  /** 红方轨迹与红方位姿都是蓝方版本换边到红方的结果。 */
  public static Trajectory<SwerveSample> forAlliance(Trajectory<SwerveSample> blue, boolean red) {
    if (red) {
      return blue.flipped();
    }
    return blue;
  }

  public static Pose2d forAlliance(Pose2d blue, boolean red) {
    if (red) {
      return ChoreoAllianceFlipUtil.flip(blue);
    }
    return blue;
  }

  public static Translation2d forAlliance(Translation2d blue, boolean red) {
    if (red) {
      return ChoreoAllianceFlipUtil.flip(blue);
    }
    return blue;
  }
}
