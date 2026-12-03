// 定义相机观测、连接状态与交付计数的记录回放边界。
// 各相机后端在此交付结构化观测，上层统一处理筛选；不经 Gson。
package frc.robot.subsystems.vision;

import org.littletonrobotics.junction.AutoLog;

public interface VisionIO extends AutoCloseable {
  @AutoLog
  class VisionIOInputs {
    public FrameObservation[] frames = new FrameObservation[0];
    public String[] cameras = new String[0];
    public boolean[] connected = new boolean[0];
    public int[] tagIds = new int[0];
    public int[] tagCameraIndices = new int[0];
    public int droppedFrames;
  }

  default void updateInputs(VisionIOInputs inputs) {}

  @Override
  default void close() {}
}
