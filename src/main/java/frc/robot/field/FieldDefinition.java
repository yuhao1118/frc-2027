// 同包的每份属性文件定义一个场地的原生布局、换边和目标。按名称直接选取，不枚举赛季。
// 布局先供视觉和手动驾驶使用。导航参数等地图输入记录或恢复后再解析。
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
  private final String identity;
  private final Fields wpilib;
  private final String resource;
  private final String flip;
  private final List<Integer> tags;
  private final String source;
  private final String course;
  private final Optional<Pose2d> alignmentPose;
  private final double approachMeters;

  public static FieldDefinition forWorld(String world, String course) {
    require(world.matches("practice|[0-9]{4}"), "未知场地 " + world);
    String name = world + ".properties";

    try (var in = FieldDefinition.class.getResourceAsStream(name)) {
      require(in != null, "缺少场地定义 " + name);
      return new FieldDefinition(
          world, course, new String(in.readAllBytes(), StandardCharsets.UTF_8));
    } catch (IOException error) {
      throw new UncheckedIOException("无法读取 " + name, error);
    }
  }

  // 日志带完整围栏版型。只用原生年份找到文件，再按完整标识核对。
  static FieldDefinition forLayout(String layoutId, String course) {
    if (layoutId.startsWith("practice-")) {
      var practice = forWorld("practice", course);
      require(
          practice.layoutId().equals(layoutId),
          "练习场版本不符，日志为 " + layoutId + "，当前为 " + practice.layoutId());
      return practice;
    }

    require(layoutId.startsWith("sim-"), "未知场地 " + layoutId);
    var field = Fields.valueOf(layoutId.substring("sim-".length()));
    var definition = forWorld(field.season, course);

    require(definition.layoutId().equals(layoutId), "场地版型不符 " + layoutId);
    return definition;
  }

  private FieldDefinition(String world, String course, String source) throws IOException {
    this.source = source;
    this.course = course;
    var data = properties(source);
    identity = data.getProperty("layout", "");
    require(!identity.isBlank(), "layout");
    flip = data.getProperty("flip", "");
    require(flip.equals("mirrorX") || flip.equals("rotate"), "flip");
    resource = data.getProperty("resource");

    if (world.equals("practice")) {
      require(
          identity.equals(FieldAssembly.PRACTICE)
              && resource != null
              && !data.containsKey("wpilib"),
          "训练场定义不符");
      wpilib = null;
    } else {
      require(resource == null && data.containsKey("wpilib"), "年度场地须指定 WPILib 版型");
      wpilib = Fields.valueOf(data.getProperty("wpilib"));
      require(world.equals(wpilib.season) && wpilib.program.equals("frc"), "年度场地不符 " + world);
    }

    if (course.isEmpty()) {
      tags = List.of();
    } else {
      require(wpilib == null && course.equals(FieldAssembly.SHORT_COURSE), "未知课程 " + course);
      tags =
          Arrays.stream(data.getProperty("shortTags", "").trim().split(" +"))
              .map(Integer::valueOf)
              .toList();
      require(tags.stream().distinct().count() == tags.size(), "短程标签重复");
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
      return identity;
    }

    return "sim-" + wpilib.name();
  }

  /** 模拟相机和机器人定位分别加载，避免共享可变的原生场地。 */
  public Field loadField() {
    if (wpilib != null) {
      return Field.loadField(wpilib);
    }

    try {
      var field = Field.loadFromResource(resource);
      require(identity.equals(field.getName()), "练习场标识与资源不符");

      if (tags.isEmpty()) {
        return field;
      }

      var local = field.getTags().stream().filter(t -> tags.contains(t.getID())).toList();
      require(local.size() == tags.size(), "短程训练标签缺失");
      return new Field(
          field.name,
          field.season,
          field.game,
          field.fieldImage,
          field.length,
          field.width,
          field.program,
          local);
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

  String course() {
    return course;
  }

  String source() {
    return source;
  }

  String mapDirectory() {
    if (wpilib == null) {
      return identity;
    }

    return wpilib.season;
  }

  /** 本次地图记录中的几何参数，角度单位为度。所有列表均为只读。 */
  public record Navigation(
      Pose2d goal,
      double nodeMeters,
      List<Translation2d> open,
      List<Translation2d> blocked,
      List<Translation2d> posts,
      double postRadius,
      List<Double> bounds,
      List<Double> directions) {}

  Navigation navigation(String recorded) throws IOException {
    var data = properties(recorded);
    require(identity.equals(data.getProperty("layout")), "layout");

    if (wpilib == null) {
      require(
          resource.equals(data.getProperty("resource")) && !data.containsKey("wpilib"), "resource");
    } else {
      require(
          wpilib.name().equals(data.getProperty("wpilib")) && !data.containsKey("resource"),
          "wpilib");
    }

    require(flip.equals(data.getProperty("flip")), "flip");
    String key = "goal";

    if (!course.isEmpty()) {
      key = "shortGoal";
    }

    var goal = pose(data, key);
    double node = scalar(data, "nodeMeters");

    require(node >= .01 && node <= 1, "nodeSizeMeters");
    var open = points(data, "open");
    var blocked = points(data, "blocked");

    // 三桩缺少任一项时不提供任务数据，单点仍按本场地图运行。
    if (wpilib != null
        || !course.isEmpty()
        || !data.keySet().containsAll(List.of("posts", "postRadius", "bounds", "directions"))) {
      return new Navigation(goal, node, open, blocked, List.of(), 0, List.of(), List.of());
    }

    var posts = points(data, "posts");
    double radius = scalar(data, "postRadius");
    var bounds = numbers(data, "bounds");

    require(
        radius > 0
            && bounds.size() == 4
            && bounds.get(0) < bounds.get(2)
            && bounds.get(1) < bounds.get(3),
        "三桩几何无效");
    return new Navigation(
        goal, node, open, blocked, posts, radius, bounds, numbers(data, "directions"));
  }

  private static Properties properties(String source) throws IOException {
    var values = new Properties();
    values.load(new StringReader(source));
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
