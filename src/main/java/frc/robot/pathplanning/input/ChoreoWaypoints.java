// 由任务入口读取 Choreo v3 编辑点与约束，不读取解算采样。
// 文件内容或读取错误作为原始输入，回放按相同规则解析。
package frc.robot.pathplanning.input;

import com.google.gson.GsonBuilder;
import com.google.gson.JsonArray;
import com.google.gson.JsonElement;
import com.google.gson.JsonObject;
import com.google.gson.Strictness;
import java.io.IOException;
import java.nio.file.Files;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import org.littletonrobotics.junction.AutoLog;
import org.littletonrobotics.junction.Logger;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.system.Filesystem;

public final class ChoreoWaypoints {
  // pose 中的旋转是车头方向。任务可另外指定过门切向，缺省时由前后点推导。
  public record Point(
      Pose2d pose,
      boolean face,
      boolean stop,
      double maxSpeed,
      double maxAccel,
      int extraTurns,
      Rotation2d tangent) {
    public Point withTangent(Rotation2d direction) {
      return new Point(pose, face, stop, maxSpeed, maxAccel, extraTurns, direction);
    }
  }

  @AutoLog
  public static class EditorInputs {
    public String source = "";
    public String error = "";
  }

  private ChoreoWaypoints() {}

  /** 构造 OpMode 时读取一次，回放从源日志恢复编辑值。 */
  public static List<Point> load(String name) {
    var inputs = new EditorInputsAutoLogged();

    if (!Logger.hasReplaySource()) {
      var file = Filesystem.getDeployDirectory().toPath().resolve("choreo").resolve(name + ".traj");

      try {
        inputs.source = Files.readString(file);
      } catch (IOException failure) {
        inputs.error = failure.toString();
      }
    }

    // 读取错误也要记录下来，回放才能拒绝同一个任务。
    Logger.processInputs("Pathfinding/Editor/" + name, inputs);

    try {
      require(inputs.error.isEmpty(), inputs.error);
      return parse(name, inputs.source);
    } catch (RuntimeException invalid) {
      Logger.recordOutput("Pathfinding/InvalidTask/" + name, invalid.toString());
      return List.of();
    }
  }

  static List<Point> parse(String name, String source) {
    var gson = new GsonBuilder().setStrictness(Strictness.STRICT).create();
    var json = gson.fromJson(source, JsonObject.class);
    require(json.get("version").getAsString().equals("3"), "version");
    require(name.equals(json.get("name").getAsString()), "name");
    require(json.getAsJsonArray("events").isEmpty(), "unsupported events");
    var params = json.getAsJsonObject("params");
    var raw = params.getAsJsonArray("waypoints");
    int size = raw.size();

    require(size > 0, "point count");
    var stops = new boolean[size];
    stops[size - 1] = true;
    var speed = new double[size];
    var accel = new double[size];

    Arrays.fill(speed, Double.MAX_VALUE);
    Arrays.fill(accel, Double.MAX_VALUE);
    applyConstraints(params.getAsJsonArray("constraints"), stops, speed, accel);

    return readPoints(raw, stops, speed, accel);
  }

  // 停车只属于一个点，区间限值在两端都生效。多个区间重叠时取更低的上限。
  private static void applyConstraints(
      JsonArray constraints, boolean[] stops, double[] speed, double[] accel) {
    int size = stops.length;

    for (var item : constraints) {
      var range = item.getAsJsonObject();

      if (!flag(range, "enabled")) {
        continue;
      }

      int from = index(range.get("from"), size);
      int to = from;

      if (range.has("to") && !range.get("to").isJsonNull()) {
        to = index(range.get("to"), size);
      }

      var data = range.getAsJsonObject("data");
      var type = data.get("type").getAsString();

      if (type.equals("StopPoint")) {
        require(from == to, "stop range");
        stops[from] = true;
        continue;
      }

      var limits =
          switch (type) {
            case "MaxVelocity" -> speed;
            case "MaxAcceleration" -> accel;
            default -> throw new IllegalArgumentException("unsupported " + type);
          };
      double max = value(data.getAsJsonObject("props"), "max");
      require(from <= to && max > 0, "invalid limit");

      for (int i = from; i <= to; i++) {
        limits[i] = Math.min(limits[i], max);
      }
    }
  }

  private static List<Point> readPoints(
      JsonArray raw, boolean[] stops, double[] speed, double[] accel) {
    var result = new ArrayList<Point>();

    for (int i = 0; i < raw.size(); i++) {
      var w = raw.get(i).getAsJsonObject();
      require(flag(w, "fixTranslation") && !flag(w, "split"), "floating or split");
      boolean face = flag(w, "fixHeading");
      require(!stops[i] || face, "stop heading");

      // 方向只有一圈，额外的整圈数必须从编辑器原始角度保留。
      double heading = value(w, "heading");
      var pose = new Pose2d(value(w, "x"), value(w, "y"), new Rotation2d(heading));

      if (i > 0) {
        var previous = result.getLast().pose().getTranslation();
        require(pose.getTranslation().getDistance(previous) > .02, "duplicate point " + (i + 1));
      }

      int turns = 0;

      if (Math.abs(heading) >= 2 * Math.PI) {
        require(stops[i], "turns require a stop");
        turns =
            Math.toIntExact(
                Math.round((heading - pose.getRotation().getRadians()) / (2 * Math.PI)));
      }

      result.add(new Point(pose, face, stops[i], speed[i], accel[i], turns, null));
    }

    return List.copyOf(result);
  }

  private static boolean flag(JsonObject object, String field) {
    var flag = object.getAsJsonPrimitive(field);
    require(flag.isBoolean(), field);
    return flag.getAsBoolean();
  }

  private static int index(JsonElement index, int size) {
    int number =
        switch (index.getAsString()) {
          case "first" -> 0;
          case "last" -> size - 1;
          default -> Integer.parseInt(index.getAsString());
        };
    require(number >= 0 && number < size, "constraint index");
    return number;
  }

  // Choreo 保存的 val 已是 SI 数值，exp 只供编辑器显示。
  private static double value(JsonObject object, String key) {
    var val = object.getAsJsonObject(key).getAsJsonPrimitive("val");
    require(val.isNumber(), key);
    double number = val.getAsDouble();
    require(Double.isFinite(number), key);

    return number;
  }

  private static void require(boolean ok, String message) {
    if (!ok) {
      throw new IllegalArgumentException(message);
    }
  }
}
