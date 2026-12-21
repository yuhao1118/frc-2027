// 当前格式交给 AdvantageKit 生成类读写。只有缺少新键时才读取旧版帧。
// 空数组表示本周期没有新曝光，不能从旧键或上周期补帧。
package frc.robot.subsystems.vision.replay;

import frc.robot.lib.vision.AprilTagFrame;
import frc.robot.subsystems.vision.VisionIOInputsAutoLogged;
import org.littletonrobotics.junction.LogTable;

public final class VisionLogInputs extends VisionIOInputsAutoLogged {
  @Override
  public void fromLog(LogTable table) {
    super.fromLog(table);
    if (table.get("Measurements") != null) {
      return;
    }
    var oldFrames = table.get("Frames", new FrameObservation[0]);
    measurements = new AprilTagFrame[oldFrames.length];
    methods = new String[oldFrames.length];
    for (int i = 0; i < oldFrames.length; i++) {
      measurements[i] = oldFrames[i].toFrame();
      methods[i] = oldFrames[i].solve().name();
    }
  }
}
