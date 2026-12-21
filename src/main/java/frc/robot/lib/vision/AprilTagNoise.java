// 把平均观测距离和实际参与标签数换成位置、航向标准差。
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
    return Math.max(
        xyFloorMeters,
        xyBaseMeters * solution.distance() * solution.distance() / solution.tagCount());
  }

  public double yawStdDev(AprilTagSolution solution) {
    return Math.max(
        yawFloorRadians,
        yawBaseRadians * solution.distance() * solution.distance() / solution.tagCount());
  }

  private static boolean positive(double value) {
    return Double.isFinite(value) && value > 0;
  }
}
