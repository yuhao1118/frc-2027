// 汇集多个相机后端的输入并保留各自连接及帧信息。
// 不按跨相机时间戳去重，等时刻的不同相机观测仍独立保留。
package frc.robot.subsystems.vision;

import frc.robot.lib.vision.AprilTagDetectionFrame;
import frc.robot.lib.vision.RobotDetectionFrame;
import java.util.ArrayList;
import java.util.List;

/** 汇集多个后端输入，不丢失等时刻不同相机的帧。 */
public final class VisionIOGroup implements VisionIO {
  private final List<VisionIO> ios;

  public VisionIOGroup(List<VisionIO> ios) {
    this.ios = List.copyOf(ios);
  }

  @Override
  public void updateInputs(VisionIOInputs inputs) {
    var frames = new ArrayList<AprilTagDetectionFrame>();
    var robots = new ArrayList<RobotDetectionFrame>();
    var methods = new ArrayList<String>();
    var names = new ArrayList<String>();
    var connected = new ArrayList<Boolean>();
    var tagIds = new ArrayList<Integer>();
    var tagCameraIndices = new ArrayList<Integer>();
    inputs.droppedFrames = 0;
    int cameraOffset = 0;

    for (var io : ios) {
      var in = new VisionIOInputs();
      io.updateInputs(in);

      // 子 IO 的 measurements 用本地相机索引；按此前累计的相机数偏移成全局索引。
      for (int i = 0; i < in.measurements.length; i++) {
        var frame = in.measurements[i];
        frames.add(frame.withCameraIndex(frame.cameraIndex() + cameraOffset));

        if (i < in.methods.length) {
          methods.add(in.methods[i]);
        } else {
          methods.add("");
        }
      }

      for (var detection : in.robotDetections) {
        robots.add(detection.withCameraIndex(detection.cameraIndex() + cameraOffset));
      }

      for (int i = 0; i < in.tagIds.length; i++) {
        tagIds.add(in.tagIds[i]);
        tagCameraIndices.add(in.tagCameraIndices[i] + cameraOffset);
      }

      names.addAll(List.of(in.cameras));

      for (boolean b : in.connected) {
        connected.add(b);
      }

      cameraOffset += in.cameras.length;
      inputs.droppedFrames += in.droppedFrames;
    }

    inputs.robotDetections = robots.toArray(RobotDetectionFrame[]::new);
    inputs.methods = methods.toArray(String[]::new);
    inputs.measurements = frames.toArray(AprilTagDetectionFrame[]::new);
    inputs.cameras = names.toArray(String[]::new);
    inputs.tagIds = tagIds.stream().mapToInt(Integer::intValue).toArray();
    inputs.tagCameraIndices = tagCameraIndices.stream().mapToInt(Integer::intValue).toArray();
    inputs.connected = new boolean[connected.size()];

    for (int i = 0; i < connected.size(); i++) {
      inputs.connected[i] = connected.get(i);
    }
  }

  @Override
  public void close() {
    for (var io : ios) {
      io.close();
    }
  }
}
