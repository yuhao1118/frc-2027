// 定义相机帧、连接状态与交付计数的记录回放边界。
// 各相机后端在此交付原始帧，上层统一处理观测筛选。
package frc.robot.subsystems.vision;

import org.littletonrobotics.junction.AutoLog;

public interface VisionIO extends AutoCloseable {
  @AutoLog
  class VisionIOInputs {
    public String[] frames = new String[0];
    public String[] cameras = new String[0];
    public boolean[] connected = new boolean[0];
    public int droppedFrames;

    /** 旧版 Limelight 载荷，仅为兼容原日志/测试保留。 */
    public long frameTimestampNs = 0;

    public double[] botpose = new double[0];
  }

  default void updateInputs(VisionIOInputs inputs) {}

  @Override
  default void close() {}
}
