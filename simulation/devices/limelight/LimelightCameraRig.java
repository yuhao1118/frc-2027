// 由 Limelight 的独立管线控制角点、地图与延迟。
// 接收同一车身姿态，只持有模拟端资源，不关闭机器人读端。
package limelight;

import com.google.gson.Gson;
import com.limelightvision.FieldMap;
import com.limelightvision.Limelight;
import com.limelightvision.PipelineConfiguration;
import com.limelightvision.sim.LimelightHardware;
import com.limelightvision.sim.LimelightSim;
import java.util.ArrayList;
import java.util.List;
import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;

public final class LimelightCameraRig implements AutoCloseable {
  private final Field field;
  private final List<LimelightSim> lights = new ArrayList<>();

  public LimelightCameraRig(Field field) {
    this.field = field;
  }

  public void add(Limelight device, Transform3d mount, long seed) {
    var camera = new LimelightSim(device, LimelightHardware.LIMELIGHT_4);
    lights.add(camera);

    // 仿真管线显式发送角点。实车管线仍由设备端配置。
    var pipeline =
        PipelineConfiguration.fromString(
            """
        {"pipeline_type":"pipe_fiducial","send_corners":1}
        """);
    camera
        .withPipeline(0, pipeline)
        .withFieldMap(fieldMap(field))
        .withCameraPose(Pose3d.ZERO.transformBy(mount))
        .withSeed(seed);
  }

  public void update(Pose3d body) {
    for (var light : lights) {
      light.update(body);
    }
  }

  // 官方地图以场地中心为原点，标签变换是按行展开的 4×4 矩阵。
  public static FieldMap fieldMap(Field field) {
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
    for (var light : lights) {
      light.close();
    }

    lights.clear();
  }
}
