// 保存可复现的传感器延迟、丢帧、偏差过大及断连场景参数。
// 故障只作用于传感器读数，不改物理真实位姿或估计器状态。
package frc.robot.simulation;

/** 显式、可复现的故障参数；从不修改估计器或控制器状态。 */
public record SensorFaults(
    double wheelRadiusScale,
    double gyroNoiseRadians,
    double gyroBiasRadians,
    double supplyVolts,
    double frictionScale,
    boolean driveDisconnected,
    boolean gyroDisconnected,
    boolean deviceReset,
    double visionLatencySeconds,
    double visionDropProbability,
    double visionOutlierProbability,
    double visionOutlierMeters) {
  public SensorFaults {
    // 输入有限性与物理范围在故障配置边界一次检查。
    for (double v :
        new double[] {
          wheelRadiusScale,
          gyroNoiseRadians,
          gyroBiasRadians,
          supplyVolts,
          frictionScale,
          visionLatencySeconds,
          visionDropProbability,
          visionOutlierProbability,
          visionOutlierMeters
        }) {
      if (!Double.isFinite(v)) {
        throw new IllegalArgumentException("Nonfinite simulation fault");
      }
    }

    if (wheelRadiusScale <= 0
        || gyroNoiseRadians < 0
        || supplyVolts <= 0
        || frictionScale <= 0
        || visionLatencySeconds < 0
        || visionDropProbability < 0
        || visionDropProbability > 1
        || visionOutlierProbability < 0
        || visionOutlierProbability > 1
        || visionOutlierMeters < 0) {
      throw new IllegalArgumentException("Invalid simulation fault parameters");
    }
  }

  public static SensorFaults nominal() {
    return new SensorFaults(1, .0003, 0, 12.5, 1, false, false, false, .06, 0, 0, 1.5);
  }
}
