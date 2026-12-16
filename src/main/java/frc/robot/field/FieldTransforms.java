// 在固定蓝方场地坐标中按联盟换边：红方目标取蓝方目标的换边副本。
// 命令冻结目标时只转换一次，定位坐标不会随联盟改变。
package frc.robot.field;

import choreo.trajectory.SwerveSample;
import choreo.trajectory.Trajectory;
import choreo.util.ChoreoAllianceFlipUtil;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform2d;

/** 固定蓝方坐标；换边由 Choreo 的联盟变换完成，轨迹和位姿用同一个变换。 */
public final class FieldTransforms {
  private FieldTransforms() {}

  /** 只比较上游给定的代价。持有辅助期间不重新选点。 */
  public static boolean shouldSwitch(double currentCost, double candidateCost, double margin) {
    return margin >= 0 && currentCost - candidateCost > margin;
  }

  /** 在已换边的目标局部坐标中后退。越过接近点所在截面后不倒回去。 */
  public static Pose2d firstTarget(Pose2d current, Pose2d goal, double distance) {
    if (distance <= 0 || current.relativeTo(goal).getX() >= -distance) {
      return goal;
    }
    return goal.transformBy(new Transform2d(-distance, 0, Rotation2d.ZERO));
  }

  public static Pose2d alignmentPose(boolean red) {
    return forAlliance(FieldConstants.ALIGN_PRACTICE_POSE, red);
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
}
