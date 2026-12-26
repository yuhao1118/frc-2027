// 分开读取 Choreo 编辑点和已经求解的时间轨迹，二者不互相兜底。
// 上电预热缓存，自动开始只取缓存，不在 autonomousInit 读文件。
package frc.robot.pathplanning.pathloader;

import choreo.Choreo;
import choreo.trajectory.SwerveSample;
import choreo.trajectory.Trajectory;
import com.google.gson.GsonBuilder;
import com.google.gson.JsonElement;
import com.google.gson.JsonObject;
import com.google.gson.Strictness;
import frc.robot.Constants.Mode;
import frc.robot.pathplanning.RoutePlanner.Point;
import java.io.IOException;
import java.nio.file.Files;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.Optional;
import java.util.regex.Pattern;
import org.littletonrobotics.junction.AutoLog;
import org.littletonrobotics.junction.Logger;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.system.Filesystem;

/** 固定轨迹由 ChoreoLib 解释，实时任务在装配期独立核对编辑点和约束。 */
public final class ChoreoPathLoader {
  private final Map<String, Optional<Trajectory<SwerveSample>>> cache = new HashMap<>();

  /** 预热：按名装载并缓存；失败记日志，不抛。 */
  public void preload(Iterable<String> names) {
    for (String name : names) {
      load(name);
    }
  }

  /** 按裸名装载；命中缓存直接返回，否则现场装载并缓存。 */
  public Optional<Trajectory<SwerveSample>> load(String name) {
    var cached = cache.get(name);
    if (cached != null) {
      return cached;
    }
    var trajectory = Choreo.<SwerveSample>loadTrajectory(name);
    if (trajectory.isEmpty()) {
      Logger.recordOutput("Auto/MissingTrajectory", name);
    }
    cache.put(name, trajectory);
    return trajectory;
  }

  @AutoLog
  public static class EditorInputs {
    public String source = "";
    public String error = "";
  }

  private final Map<String, List<Point>> waypoints = new HashMap<>();

  /** 保存原始编辑值，回放从源日志恢复，绝不读取当前磁盘上的新路线。 */
  public List<Point> loadWaypoints(String name, Mode mode) {
    if (!name.matches("[A-Za-z0-9_-]+")) throw new IllegalArgumentException(name);
    return waypoints.computeIfAbsent(name, key -> readWaypoints(key, mode));
  }

  private List<Point> readWaypoints(String name, Mode mode) {
    var inputs = new EditorInputsAutoLogged();
    if (mode == Mode.SIM) {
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
    var json =
        new GsonBuilder()
            .setStrictness(Strictness.STRICT)
            .create()
            .fromJson(source, JsonObject.class);
    require(
        json != null
            && json.get("version").toString().equals("3")
            && name.equals(json.get("name").getAsString()),
        "name/version");
    require(json.getAsJsonArray("events").isEmpty(), "unsupported events");
    var params = json.getAsJsonObject("params");
    var raw = params.getAsJsonArray("waypoints");
    int size = raw.size();
    require(size > 0 && size <= 32, "point count");
    var stops = new boolean[size];
    stops[size - 1] = true;
    var speed = new double[size];
    var accel = new double[size];
    Arrays.fill(speed, Double.MAX_VALUE);
    Arrays.fill(accel, Double.MAX_VALUE);
    for (var item : params.getAsJsonArray("constraints")) {
      var range = item.getAsJsonObject();
      if (!flag(range, "enabled")) continue;
      int from = index(range.get("from"), size);
      int to = from;
      if (range.has("to") && !range.get("to").isJsonNull()) to = index(range.get("to"), size);
      var data = range.getAsJsonObject("data");
      var type = data.get("type").getAsString();
      require(to >= from, "constraint order");
      if (type.equals("StopPoint")) {
        require(from == to, "stop range");
        stops[from] = true;
        continue;
      }
      var props = data.getAsJsonObject("props");
      double[] limits;
      double limit;
      switch (type) {
        case "MaxVelocity" -> {
          limits = speed;
          limit = value(props, "max", "m/s");
        }
        case "MaxAcceleration" -> {
          limits = accel;
          limit = value(props, "max", "m/s^2");
        }
        default -> throw new IllegalArgumentException("unsupported " + type);
      }
      require(limit > 0, "nonpositive " + type);
      for (int i = from; i <= to; i++) limits[i] = Math.min(limits[i], limit);
    }
    var result = new ArrayList<Point>();
    for (int i = 0; i < size; i++) {
      try {
        var w = raw.get(i).getAsJsonObject();
        require(flag(w, "fixTranslation") && !flag(w, "split"), "floating or split");
        boolean face = flag(w, "fixHeading");
        require(!stops[i] || face, "stop heading");
        // Rotation2d 只保存朝向，保留编辑器的展开角才能分辨整圈。
        double heading = value(w, "heading", "rad");
        var pose = new Pose2d(value(w, "x", "m"), value(w, "y", "m"), new Rotation2d(heading));
        if (i > 0)
          require(
              pose.getTranslation().getDistance(result.getLast().pose().getTranslation()) > .02,
              "duplicate");
        int turns = 0;
        if (Math.abs(heading) >= 2 * Math.PI) {
          require(stops[i], "turns require a stop");
          turns =
              Math.toIntExact(
                  Math.round((heading - pose.getRotation().getRadians()) / (2 * Math.PI)));
        }
        result.add(new Point(pose, face, stops[i], speed[i], accel[i], turns));
      } catch (RuntimeException invalid) {
        throw new IllegalArgumentException(
            "point " + (i + 1) + " " + invalid.getMessage(), invalid);
      }
    }
    return List.copyOf(result);
  }

  private static boolean flag(JsonObject object, String field) {
    var flag = object.getAsJsonPrimitive(field);
    require(flag.isBoolean(), field);
    return flag.getAsBoolean();
  }

  private static int index(JsonElement index, int size) {
    if (index.getAsString().equals("first")) return 0;
    if (index.getAsString().equals("last")) return size - 1;
    int number = Integer.parseInt(index.toString());
    require(number >= 0 && number < size, "constraint index");
    return number;
  }

  // 编辑器在表达式无法求值时可能保留旧 val。只接受可核对的常量，不执行表达式。
  private static double value(JsonObject object, String key, String unit) {
    var field = object.getAsJsonObject(key);
    var val = field.getAsJsonPrimitive("val");
    String expression = field.get("exp").getAsString().trim();
    var literal =
        Pattern.compile("([+-]?(?:[0-9]+(?:\\.[0-9]*)?|\\.[0-9]+)(?:[Ee][+-]?[0-9]+)?)\\s*(.*)")
            .matcher(expression);
    require(val.isNumber() && literal.matches(), key);
    var suffix = literal.group(2).replace(" ", "");
    double expected = Double.parseDouble(literal.group(1));
    if (unit.equals("rad") && suffix.equals("deg")) expected = Math.toRadians(expected);
    else require(suffix.equals(unit), key + " unit");
    double number = val.getAsDouble();
    require(Double.isFinite(number) && Math.abs(number - expected) <= 1e-9, key + " stale");
    return number;
  }

  private static void require(boolean ok, String message) {
    if (!ok) throw new IllegalArgumentException(message);
  }
}
