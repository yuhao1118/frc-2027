// 平移与航向标准差按平均观测距离的平方放大，按参与解算的标签数的平方缩小。
// 每台相机传入自己的系数和下限，近距离也保留误差下限。
package frc.robot.lib.vision;

public record AprilTagNoise(
    double xyBaseMeters, double xyFloorMeters, double yawBaseRadians, double yawFloorRadians) {
  public AprilTagNoise {
    if (!positive(xyBaseMeters)
        || !positive(xyFloorMeters)
        || !positive(yawBaseRadians)
        || !positive(yawFloorRadians)) {
      throw new IllegalArgumentException("Expected positive finite vision noise coefficients");
    }
  }

  public double xyStdDev(AprilTagSolution solution) {
    return Math.max(xyFloorMeters, xyBaseMeters * scale(solution));
  }

  public double yawStdDev(AprilTagSolution solution) {
    return Math.max(yawFloorRadians, yawBaseRadians * scale(solution));
  }

  private static double scale(AprilTagSolution solution) {
    double ratio = solution.distance() / solution.tagCount();
    return ratio * ratio;
  }

  private static boolean positive(double value) {
    return Double.isFinite(value) && value > 0;
  }
}
