// 从本次选定的目录或回放记录读取场地定义，供寻路、定位和模拟相机共用。
// 导航参数等地图装配时再解析，地图不可用时仍能手动驾驶。
package frc.robot.field;

import choreo.util.ChoreoAllianceFlipUtil.Flipper;
import java.io.IOException;
import java.io.StringReader;
import java.io.UncheckedIOException;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Optional;
import java.util.Properties;
import org.wpilib.fields.Field;
import org.wpilib.fields.Fields;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;

public final class FieldDefinition {
  private static FieldDefinition selected;

  private final Fields wpilib;
  private final String resource;
  private final String flip;
  private final Properties data;
  private final String source;
  private final String world;
  private final Optional<Pose2d> alignmentPose;
  private final double approachMeters;

  public static FieldDefinition selected() {
    if (selected == null) {
      var settings = properties(readResource("/fields/field.properties"));
      selected = forWorld(settings.getProperty("world"));
    }

    return selected;
  }

  public static FieldDefinition forWorld(String world) {
    return new FieldDefinition(world, readResource("/navigation/" + world + "/layout.properties"));
  }

  static String readResource(String path) {
    try (var in = FieldDefinition.class.getResourceAsStream(path)) {
      require(in != null, "缺少场地资源 " + path);
      return new String(in.readAllBytes(), StandardCharsets.UTF_8);
    } catch (IOException error) {
      throw new UncheckedIOException("无法读取 " + path, error);
    }
  }

  FieldDefinition(String world, String source) {
    this.world = world;
    this.source = source;
    data = properties(source);
    flip = data.getProperty("flip", "");
    require(flip.equals("mirrorX") || flip.equals("rotate"), "flip");
    resource = data.getProperty("resource");

    if (world.equals("practice")) {
      require(resource != null && !data.containsKey("wpilib"), "训练场定义不符");
      wpilib = null;
    } else {
      require(resource == null && data.containsKey("wpilib"), "年度场地须指定 WPILib 版型");
      wpilib = Fields.valueOf(data.getProperty("wpilib"));
      require(world.equals(wpilib.season) && wpilib.program.equals("frc"), "年度场地不符 " + world);
    }

    if (data.containsKey("alignment")) {
      alignmentPose = Optional.of(pose(data, "alignment"));
      approachMeters = scalar(data, "approachMeters");
      require(approachMeters >= 0, "approachMeters");
    } else {
      require(!data.containsKey("approachMeters"), "缺少对位目标");
      alignmentPose = Optional.empty();
      approachMeters = 0;
    }
  }

  public String layoutId() {
    if (wpilib == null) {
      return FieldAssembly.PRACTICE;
    }

    return wpilib.name();
  }

  /** 模拟相机和机器人定位分别加载，避免共享可变的原生场地。 */
  public Field loadField() {
    if (wpilib != null) {
      return Field.loadField(wpilib);
    }

    try {
      var field = Field.loadFromResource(resource);
      require(FieldAssembly.PRACTICE.equals(field.getName()), "练习场标识与资源不符");

      return field;
    } catch (IOException error) {
      throw new UncheckedIOException("无法读取 " + resource, error);
    }
  }

  Flipper flipper(Field field) {
    double length = field.getFieldLength();
    double width = field.getFieldWidth();

    if (flip.equals("mirrorX")) {
      return Flipper.mirroredX(length, width);
    }

    return Flipper.rotatedAround(length, width);
  }

  Optional<Pose2d> alignmentPose() {
    return alignmentPose;
  }

  double approachMeters() {
    return approachMeters;
  }

  public String world() {
    return world;
  }

  public boolean practice() {
    return wpilib == null;
  }

  String source() {
    return source;
  }

  /** 本次地图记录中的几何参数，角度单位为度。所有列表均为只读。 */
  public record Navigation(
      Pose2d goal,
      double nodeMeters,
      List<Translation2d> open,
      List<Translation2d> blocked,
      List<Translation2d> posts,
      double postRadius,
      List<Double> bounds) {}

  Navigation navigation() {
    var goal = pose(data, "goal");
    double node = scalar(data, "nodeMeters");

    require(node >= .01 && node <= 1, "nodeSizeMeters");
    var open = points(data, "open");
    var blocked = points(data, "blocked");

    // 未布桩的地图只使用自身栅格。练习场必须有完整桩位，不能漏掉实物。
    if (!data.containsKey("posts") && wpilib != null) {
      return new Navigation(goal, node, open, blocked, List.of(), 0, List.of());
    }

    var posts = points(data, "posts");
    double radius = scalar(data, "postRadius");
    var bounds = numbers(data, "bounds");

    require(
        posts.size() == 3
            && radius > 0
            && bounds.size() == 4
            && bounds.get(0) < bounds.get(2)
            && bounds.get(1) < bounds.get(3),
        "三桩几何无效");
    return new Navigation(goal, node, open, blocked, posts, radius, bounds);
  }

  private static Properties properties(String source) {
    var values = new Properties();

    try {
      values.load(new StringReader(source));
    } catch (IOException error) {
      throw new UncheckedIOException(error);
    }

    return values;
  }

  private static List<Double> numbers(Properties data, String key) {
    var text = data.getProperty(key);
    require(text != null && !text.isBlank(), key);
    var values = Arrays.stream(text.trim().split(" +")).map(Double::valueOf).toList();
    require(values.stream().allMatch(Double::isFinite), key);

    return values;
  }

  private static double scalar(Properties data, String key) {
    var values = numbers(data, key);
    require(values.size() == 1, key);
    return values.getFirst();
  }

  private static Pose2d pose(Properties data, String key) {
    var values = numbers(data, key);
    require(values.size() == 3, key);
    return new Pose2d(values.get(0), values.get(1), Rotation2d.fromDegrees(values.get(2)));
  }

  private static List<Translation2d> points(Properties data, String key) {
    var values = numbers(data, key);
    require(values.size() % 2 == 0, key);
    var points = new ArrayList<Translation2d>();

    for (int i = 0; i < values.size(); i += 2) {
      points.add(new Translation2d(values.get(i), values.get(i + 1)));
    }

    return List.copyOf(points);
  }

  static void require(boolean valid, String reason) {
    if (!valid) {
      throw new IllegalArgumentException(reason);
    }
  }
}
