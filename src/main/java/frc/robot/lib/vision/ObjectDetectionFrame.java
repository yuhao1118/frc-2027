// 物体相机一帧中的一个检测框。多框共享同一曝光，空帧用类别 -1 保留时间。
// 时间单位为秒，角度沿用 PhotonVision 的度数和方向，交给物体检测器换算。
package frc.robot.lib.vision;

public record ObjectDetectionFrame(
    int cameraIndex,
    long sequence,
    double captureTime,
    double publishTime,
    double timeSyncAge,
    int classId,
    double confidence,
    double yawDeg,
    double pitchDeg) {

  public ObjectDetectionFrame withCameraIndex(int index) {
    return new ObjectDetectionFrame(
        index,
        sequence,
        captureTime,
        publishTime,
        timeSyncAge,
        classId,
        confidence,
        yawDeg,
        pitchDeg);
  }
}
