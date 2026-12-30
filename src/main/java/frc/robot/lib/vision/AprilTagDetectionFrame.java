// 一次曝光的身份、时刻与测量结果，时间均为同一时基的秒数。
// 单相机从索引 0 开始，组合后只替换索引。无解帧也保留原来的时间。
package frc.robot.lib.vision;

public record AprilTagDetectionFrame(
    int cameraIndex,
    long sequence,
    double captureTime,
    double publishTime,
    double timeSyncAge,
    AprilTagSolution solution,
    AprilTagNoise noise) {

  public static final double UNKNOWN_SYNC_AGE = -1;

  public AprilTagDetectionFrame withCameraIndex(int index) {
    return new AprilTagDetectionFrame(
        index, sequence, captureTime, publishTime, timeSyncAge, solution, noise);
  }
}
