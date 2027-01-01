// 按平均距离、参与标签数和单标签歧义计算平移与航向标准差。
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
    double distance = solution.distance();
    double sigma = xyBaseMeters * distance * distance / solution.tagCount();
    // 近处低歧义单标签也能快速纠正平移，包括陀螺仪辅助解。负歧义表示未知。
    if (solution.tagCount() == 1
        && distance <= 3
        && solution.ambiguity() >= 0
        && solution.ambiguity() <= .10) {
      sigma = Math.min(sigma, .04);
    }
    return Math.max(xyFloorMeters, sigma);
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
