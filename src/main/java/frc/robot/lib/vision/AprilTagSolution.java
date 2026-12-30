// 表达一张图能提供的位姿和航向证据，不记录厂商算法名称。
// 整车位姿采用场地中心坐标，单位为米和弧度。只统计实际参与解算的标签。
package frc.robot.lib.vision;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;

public record AprilTagSolution(
    double x,
    double y,
    double z,
    double roll,
    double pitch,
    double yaw,
    int tagCount,
    double distance,
    double ambiguity,
    Status status,
    HeadingSource headingSource) {

  public enum Status {
    SOLVED,
    NO_SOLUTION,
    NO_TAGS,
    WEAK_SINGLE_TAG,
    INVALID_DATA
  }

  /** 只有独立的优质单标签或多标签能提供确认场地位姿的证据。 */
  public enum HeadingSource {
    ASSISTED,
    SINGLE_TAG,
    QUALIFIED_SINGLE_TAG,
    MULTI_TAG,
    NONE;

    // 这里判断航向是否由相机独立测得。普通单标签可以参与航向融合，但不能用来首次确认场地位姿。
    public boolean independent() {
      return switch (this) {
        case MULTI_TAG, QUALIFIED_SINGLE_TAG, SINGLE_TAG -> true;
        case ASSISTED, NONE -> false;
      };
    }
  }

  public static AprilTagSolution solved(
      Pose3d pose, int count, double distance, double ambiguity, HeadingSource heading) {
    var rotation = pose.getRotation();
    return new AprilTagSolution(
        pose.getX(),
        pose.getY(),
        pose.getZ(),
        rotation.getX(),
        rotation.getY(),
        rotation.getZ(),
        count,
        distance,
        ambiguity,
        Status.SOLVED,
        heading);
  }

  public static AprilTagSolution rejected(Status reason) {
    if (reason == Status.SOLVED) {
      throw new IllegalArgumentException("Missing pose for solved frame");
    }

    return new AprilTagSolution(0, 0, 0, 0, 0, 0, 0, 0, -1, reason, HeadingSource.NONE);
  }

  public Pose2d pose() {
    return new Pose2d(x, y, new Rotation2d(yaw));
  }

  public boolean independentHeading() {
    return status == Status.SOLVED && headingSource.independent();
  }

  public boolean hasRequiredTags() {
    return switch (headingSource) {
      case MULTI_TAG -> tagCount >= 2;
      case QUALIFIED_SINGLE_TAG, SINGLE_TAG -> tagCount == 1;
      case ASSISTED -> tagCount > 0;
      case NONE -> false;
    };
  }

  public boolean isFinite() {
    return Double.isFinite(x)
        && Double.isFinite(y)
        && Double.isFinite(z)
        && Double.isFinite(roll)
        && Double.isFinite(pitch)
        && Double.isFinite(yaw)
        && Double.isFinite(distance)
        && Double.isFinite(ambiguity);
  }
}
