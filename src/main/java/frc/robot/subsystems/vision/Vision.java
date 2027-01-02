// 每拍读取并记录一次所有相机输入，协调标签定位和物体投影。
// 底盘在两次检测之间发布融合状态，物体投影只使用已发布的历史。
package frc.robot.subsystems.vision;

import frc.robot.subsystems.drive.Drive;
import java.util.ArrayList;
import java.util.List;
import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.fields.Field;

public final class Vision implements AutoCloseable {
  private final VisionIO io;
  private final VisionIOInputsAutoLogged inputs = new VisionIOInputsAutoLogged();
  private final Drive drive;
  private final DoubleSupplier clock;
  private final AprilTagDetector aprilTagDetector;
  private final List<ObjectDetector> detectors;

  public Vision(VisionIO io, Field field, Drive drive, DoubleSupplier clock) {
    this(io, field, drive, clock, List.of());
  }

  Vision(
      VisionIO io, Field field, Drive drive, DoubleSupplier clock, List<ObjectDetector> detectors) {
    this.io = io;
    this.drive = drive;
    this.clock = clock;
    aprilTagDetector = new AprilTagDetector(field, drive::addVisionObservation);
    this.detectors = List.copyOf(detectors);
  }

  public void updateInputs() {
    io.updateInputs(inputs);
    Logger.processInputs("Vision/Frames", inputs);
    for (int i = 0; i < inputs.cameras.length; i++) {
      Logger.recordOutput("Vision/" + inputs.cameras[i] + "/Connected", inputs.connected[i]);
    }

    double now = clock.getAsDouble();
    aprilTagDetector.update(inputs, now);
    drive.publishState();
    for (var detector : detectors) {
      detector.update(inputs, now);
    }
  }

  /** 只读本周期已记录的连接状态，不把无可见标签当作断连。 */
  public List<String> disconnectedCameras() {
    var missing = new ArrayList<String>();

    for (int index = 0; index < inputs.cameras.length; index++) {
      if (!inputs.connected[index]) {
        missing.add(inputs.cameras[index]);
      }
    }

    return List.copyOf(missing);
  }

  @Override
  public void close() {
    try (io;
        aprilTagDetector) {
      // 先释放告警，再关闭设备。
    }
  }
}
