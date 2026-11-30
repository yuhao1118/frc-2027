// 汇集多个相机后端的输入并保留各自连接及帧信息。
// 不按跨相机时间戳去重，等时刻的不同相机观测仍独立保留。
package frc.robot.subsystems.vision;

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
    var frames = new ArrayList<String>();
    var names = new ArrayList<String>();
    var connected = new ArrayList<Boolean>();
    inputs.droppedFrames = 0;
    for (var io : ios) {
      var in = new VisionIOInputs();
      io.updateInputs(in);
      frames.addAll(List.of(in.frames));
      names.addAll(List.of(in.cameras));
      for (boolean b : in.connected) {
        connected.add(b);
      }
      inputs.droppedFrames += in.droppedFrames;
    }
    inputs.frames = frames.toArray(String[]::new);
    inputs.cameras = names.toArray(String[]::new);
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
