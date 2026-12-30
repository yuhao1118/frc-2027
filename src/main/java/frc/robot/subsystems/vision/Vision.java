// 每拍读取并记录一次所有相机输入，协调标签定位与车辆测距。
// 底盘在两次检测之间发布融合状态，车辆投影只使用已发布的历史。
package frc.robot.subsystems.vision;

import frc.robot.robotstate.ObstacleState;
import frc.robot.robotstate.PoseState;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.vision.VisionAssembly.RobotCameraInputs;
import java.util.ArrayList;
import java.util.List;
import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.fields.Field;
import org.wpilib.system.Timer;

public final class Vision implements AutoCloseable {
  private final VisionIO io;
  private final VisionIOInputsAutoLogged inputs = new VisionIOInputsAutoLogged();
  private final Drive drive;
  private final DoubleSupplier clock;
  private final AprilTagDetector aprilTagDetector;
  private final RobotDetector robotDetector;

  public Vision(
      VisionIO io, Field field, Drive drive, PoseState poseState, ObstacleState obstacles) {
    this(
        io,
        field,
        drive,
        Timer::getTimestamp,
        new RobotDetector(field, new RobotCameraInputs(), poseState, obstacles));
  }

  Vision(VisionIO io, Field field, Drive drive, DoubleSupplier clock, RobotDetector robotDetector) {
    this.io = io;
    this.drive = drive;
    this.clock = clock;
    aprilTagDetector = new AprilTagDetector(field, drive::addVisionObservation);
    this.robotDetector = robotDetector;
  }

  public void updateInputs() {
    io.updateInputs(inputs);
    Logger.processInputs("Vision/Frames", inputs);
    recordConnections();

    double now = clock.getAsDouble();
    aprilTagDetector.update(inputs, now);
    drive.publishState();
    robotDetector.update(inputs, now);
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

  private void recordConnections() {
    for (int i = 0; i < inputs.cameras.length; i++) {
      Logger.recordOutput("Vision/" + inputs.cameras[i] + "/Connected", inputs.connected[i]);
    }
  }

  @Override
  public void close() {
    try (io;
        aprilTagDetector) {
      // 先释放告警，再关闭设备。
    }
  }
}
