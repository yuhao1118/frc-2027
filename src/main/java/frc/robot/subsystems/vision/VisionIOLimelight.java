// 从 Limelight 网络主题读取蓝方位姿载荷与心跳。
// 摄像和标签解算由相机服务完成，此处只解析并交付统一帧。
package frc.robot.subsystems.vision;

import frc.robot.config.RobotProfile.Camera;
import java.util.ArrayList;
import java.util.function.DoubleSupplier;
import org.wpilib.networktables.DoubleArraySubscriber;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.PubSubOption;

/** Limelight 板载服务负责相机采集与 AprilTag 解算。 */
public final class VisionIOLimelight implements VisionIO {
  private final DoubleArraySubscriber pose;
  private final String name;
  private final DoubleSupplier clock;
  private long lastTimestamp;

  public VisionIOLimelight(Camera config, DoubleSupplier clock) {
    this.clock = clock;
    name = config.name();
    var table = NetworkTableInstance.getDefault().getTable(name);
    // MegaTag1 提供独立航向估计，含初始场地朝向。
    pose =
        table
            .getDoubleArrayTopic("botpose_wpiblue")
            .subscribe(
                new double[0],
                PubSubOption.periodic(0.01),
                PubSubOption.SEND_ALL,
                PubSubOption.KEEP_DUPLICATES);
    table
        .getEntry("camerapose_robotspace_set")
        .setDoubleArray(
            new double[] {
              config.x(),
              config.y(),
              config.z(),
              Math.toDegrees(config.roll()),
              Math.toDegrees(config.pitch()),
              Math.toDegrees(config.yaw())
            });
  }

  @Override
  public void updateInputs(VisionIOInputs inputs) {
    // 一次原子读把位姿、延迟、标签元数据与发布时间戳一起取回。
    // 只用最新帧，等待下一帧时不重复积分旧帧。
    var frames = new ArrayList<String>();
    var queue = pose.readQueue();
    int start = Math.max(0, queue.length - 32);
    inputs.droppedFrames += start;
    for (int i = start; i < queue.length; i++) {
      var sample = queue[i];
      if (sample.timestamp <= lastTimestamp) {
        continue;
      }
      lastTimestamp = sample.timestamp;
      LimelightFrame.parse(sample.timestamp, sample.value)
          .ifPresent(f -> frames.add(CameraFrame.limelight(name, sample.timestamp, f).json()));
    }
    inputs.frames = frames.toArray(String[]::new);
    inputs.cameras = new String[] {name};
    double age = clock.getAsDouble() - pose.getAtomic().timestamp / 1e9;
    inputs.connected = new boolean[] {lastTimestamp > 0 && age >= 0 && age < .5};
  }

  @Override
  public void close() {
    pose.close();
  }
}
