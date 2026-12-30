// 每周期排空一次 WPILib Limelight 队列，连接、显示和定位使用同一批读取。
// 只读设备结果，场地图与安装参数由实车设备配置。仿真复用本读取端。
package frc.robot.subsystems.vision.limelight;

import frc.robot.field.FieldGeometry;
import frc.robot.subsystems.vision.VisionConfig.Camera;
import frc.robot.subsystems.vision.VisionIO;
import java.util.Arrays;
import java.util.Set;
import org.wpilib.drivers.vision.limelight.Limelight;
import org.wpilib.drivers.vision.limelight.LimelightResults;
import org.wpilib.fields.Field;

public final class VisionIOLimelight implements VisionIO {
  private final String logicalName;
  private final Limelight camera;
  private final LimelightFrameAdapter adapter;
  private final Set<Integer> fieldTagIds;
  private int[] tagIds = new int[0];
  private LimelightResults latest;
  private long lastSequence = -1;
  private int dropped;

  public VisionIOLimelight(Camera config, Field field) {
    this(new Limelight(config.deviceName()), config, field);
  }

  public VisionIOLimelight(Limelight camera, Camera config, Field field) {
    this.camera = camera;
    logicalName = config.name();
    fieldTagIds = FieldGeometry.tagIds(field);
    adapter = new LimelightFrameAdapter(config, field);
  }

  @Override
  public void updateInputs(VisionIOInputs inputs) {
    var results = camera.readResultsQueue();
    boolean connected = updateConnection(results);

    updateVisibleTags(connected, results);
    var frames = adaptFrames(results);

    if (!connected) {
      lastSequence = -1;
    }

    inputs.setCamera(logicalName, connected, tagIds, dropped, frames);
  }

  // isConnected() 会再读一次最新结果，可能读到尚未排队处理的下一帧。
  private boolean updateConnection(LimelightResults[] results) {
    if (results.length > 0) {
      latest = results[results.length - 1];
    }

    return latest != null
        && latest.receiveTimestampSeconds > 0
        && latest.getAgeSeconds() <= Limelight.STALE_FRAME_SECONDS;
  }

  private void updateVisibleTags(boolean connected, LimelightResults[] results) {
    if (!connected) {
      tagIds = new int[0];
    } else if (results.length > 0) {
      tagIds =
          Arrays.stream(latest.fiducialTargets)
              .mapToInt(tag -> tag.fiducialId)
              .filter(fieldTagIds::contains)
              .distinct()
              .sorted()
              .toArray();
    }
  }

  private CameraFrame[] adaptFrames(LimelightResults[] results) {
    var frames = new CameraFrame[results.length];

    for (int i = 0; i < results.length; i++) {
      var result = results[i];

      // 仅记录同一段连接中由序号直接观察到的缺帧，重启和序号回绕重新计起。
      if (lastSequence >= 0 && result.frameIndex > lastSequence) {
        long missed = result.frameIndex - lastSequence - 1;
        dropped += (int) Math.min(Integer.MAX_VALUE - dropped, missed);
      }

      lastSequence = result.frameIndex;
      frames[i] = adapter.toFrame(result);
    }

    return frames;
  }

  @Override
  public void close() {
    camera.close();
  }
}
