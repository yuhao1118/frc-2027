// 定义相机观测、连接状态与交付计数的记录回放边界。
// 各相机后端在此交付结构化观测，上层统一处理筛选；不经 Gson。
package frc.robot.subsystems.vision;

import frc.robot.lib.vision.AprilTagDetectionFrame;
import frc.robot.lib.vision.ObjectDetectionFrame;
import org.littletonrobotics.junction.AutoLog;

public interface VisionIO extends AutoCloseable {
  /** 适配时将解与方法绑定，记录时分栏。方法名仅用于排查。 */
  record CameraFrame(AprilTagDetectionFrame measurement, String method) {}

  @AutoLog
  class VisionIOInputs {
    public AprilTagDetectionFrame[] measurements = new AprilTagDetectionFrame[0];
    public ObjectDetectionFrame[] objectDetections = new ObjectDetectionFrame[0];
    public String[] methods = new String[0];
    public String[] cameras = new String[0];
    public boolean[] connected = new boolean[0];
    public int[] tagIds = new int[0];
    public int[] tagCameraIndices = new int[0];
    public int droppedFrames;

    public void setCamera(
        String name, boolean online, int[] visibleIds, int dropped, CameraFrame[] frames) {
      cameras = new String[] {name};
      connected = new boolean[] {online};
      tagIds = visibleIds;
      tagCameraIndices = new int[visibleIds.length];
      droppedFrames = dropped;
      objectDetections = new ObjectDetectionFrame[0];
      measurements = new AprilTagDetectionFrame[frames.length];
      methods = new String[frames.length];

      for (int i = 0; i < frames.length; i++) {
        measurements[i] = frames[i].measurement();
        methods[i] = frames[i].method();
      }
    }
  }

  default void updateInputs(VisionIOInputs inputs) {}

  @Override
  default void close() {}
}
