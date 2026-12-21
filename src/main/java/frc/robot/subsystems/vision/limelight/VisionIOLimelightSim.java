// 官方 LimelightSim 依据底盘模型和共享场地拍摄，发布完整帧。
// 仿真只配置虚拟相机，真实读取端照常走 NetworkTables。
package frc.robot.subsystems.vision.limelight;

import com.google.gson.Gson;
import com.limelightvision.FieldMap;
import com.limelightvision.Limelight;
import com.limelightvision.PipelineConfiguration;
import com.limelightvision.sim.LimelightHardware;
import com.limelightvision.sim.LimelightSim;
import frc.robot.lib.vision.AprilTagFrame;
import frc.robot.subsystems.vision.VisionConfig.Camera;
import frc.robot.subsystems.vision.VisionIO;
import java.util.ArrayList;
import java.util.List;
import java.util.function.IntSupplier;
import java.util.function.Supplier;
import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.system.Timer;

public final class VisionIOLimelightSim implements VisionIO {
  // 官方默认管线不发角点。只在虚拟相机启用，实车由设备端配置。
  private static final PipelineConfiguration APRIL_TAG_PIPELINE =
      PipelineConfiguration.fromString(
          """
          {"pipeline_type":"pipe_fiducial","send_corners":1}
          """);

  private final LimelightSim simulator;
  private final VisionIOLimelight reader;
  private final Supplier<Pose2d> modelPose;
  private final IntSupplier placements;
  private int lastPlacement;
  private double placedAt = Double.NEGATIVE_INFINITY;

  public VisionIOLimelightSim(
      String id,
      Camera config,
      Field field,
      Supplier<Pose2d> modelPose,
      IntSupplier placements,
      long seed) {
    this.modelPose = modelPose;
    this.placements = placements;
    lastPlacement = placements.getAsInt();
    var camera = new Limelight("sim-" + id + "-" + config.name());
    reader = new VisionIOLimelight(camera, config, field);
    simulator =
        new LimelightSim(camera, LimelightHardware.LIMELIGHT_4)
            .withPipeline(0, APRIL_TAG_PIPELINE)
            .withFieldMap(fieldMap(field))
            .withCameraPose(Pose3d.ZERO.transformBy(config.robotToCamera()))
            .withSeed(seed);
  }

  @Override
  public void updateInputs(VisionIOInputs inputs) {
    if (lastPlacement != placements.getAsInt()) {
      lastPlacement = placements.getAsInt();
      placedAt = Timer.getMonotonicTimestamp();
    }
    simulator.update(modelPose.get());
    reader.updateInputs(inputs);
    if (placedAt != Double.NEGATIVE_INFINITY) {
      discardPreviousPlacement(inputs);
    }
  }

  // 每次官方 update 最多发布一帧，读取端随即排空本相机队列。
  // 新位置的第一张照片到达前，同时清除模型搬动前的检测线和位姿。
  private void discardPreviousPlacement(VisionIOInputs inputs) {
    if (inputs.measurements.length > 0 && inputs.measurements[0].captureTime() >= placedAt) {
      placedAt = Double.NEGATIVE_INFINITY;
      return;
    }
    inputs.measurements = new AprilTagFrame[0];
    inputs.methods = new String[0];
    inputs.tagIds = new int[0];
    inputs.tagCameraIndices = new int[0];
  }

  // 官方地图以场地中心为原点，标签变换是按行展开的 4×4 矩阵。
  static FieldMap fieldMap(Field field) {
    record Fiducial(int id, double[] transform) {}
    record MapData(double fieldlength, double fieldwidth, List<Fiducial> fiducials) {}
    double length = field.getFieldLength();
    double width = field.getFieldWidth();
    var center = new Pose3d(length / 2, width / 2, 0, Rotation3d.ZERO);
    var tags = new ArrayList<Fiducial>();
    for (var tag : field.getTags()) {
      var pose = field.getTagPose(tag.getID()).orElseThrow().relativeTo(center);
      tags.add(new Fiducial(tag.getID(), pose.toMatrix().getData()));
    }
    return FieldMap.fromString(new Gson().toJson(new MapData(length, width, tags)));
  }

  @Override
  public void close() {
    simulator.close();
    reader.close();
  }
}
