// 在自动执行前校验部署轨迹的字节、模型来源、格式及运动约束。
// 文件与解码错误在这里报出，校验通过的轨迹才交给 Choreo 加载。
package frc.robot.commands.auto;

import choreo.Choreo;
import choreo.trajectory.SwerveSample;
import choreo.trajectory.Trajectory;
import com.google.gson.JsonArray;
import com.google.gson.JsonElement;
import com.google.gson.JsonObject;
import com.google.gson.JsonParseException;
import com.google.gson.JsonParser;
import frc.robot.config.RobotProfile;
import frc.robot.generated.ChoreoTraj;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import org.wpilib.system.Filesystem;

/** 在 Choreo 输出前校验实际部署字节与动力学约束。 */
public final class TrajectoryRepository {
  private final Path root;
  private final RobotProfile profile;

  public TrajectoryRepository(RobotProfile profile) {
    this.root = Filesystem.getDeployDirectory().toPath().resolve("choreo");
    this.profile = profile;
  }

  public Trajectory<SwerveSample> load(String name) {
    String key = profile.id() + "-" + name;
    Path path = root.resolve(key + ".traj");
    var manifest =
        decodeObject(readAsset(root.resolve("manifest.json")), root.resolve("manifest.json"));
    var item = requiredObject(requiredObject(manifest, "trajectories"), key);
    String data = readAsset(path);
    verifyConsistency(key, item, data);
    verifySchema(decodeObject(data, path));
    // 库解析器负责插值、分段和事件格式，以它为准。
    var trajectory =
        Choreo.<SwerveSample>loadTrajectory(key)
            .orElseThrow(() -> new IllegalArgumentException("Choreo parser rejected " + path));
    validate(trajectory, profile);
    return trajectory;
  }

  private static String readAsset(Path path) {
    try {
      return Files.readString(path);
    } catch (IOException e) {
      throw new IllegalArgumentException("Cannot read " + path, e);
    }
  }

  private static JsonObject decodeObject(String data, Path path) {
    JsonElement json;
    try {
      json = JsonParser.parseString(data);
    } catch (JsonParseException e) {
      throw new IllegalArgumentException("Invalid JSON in " + path, e);
    }
    if (!json.isJsonObject()) {
      throw new IllegalArgumentException("Expected JSON object in " + path);
    }
    return json.getAsJsonObject();
  }

  private void verifyConsistency(String key, JsonObject item, String data) {
    String model = requiredString(item, "modelSHA256");
    String checksum = requiredString(item, "sha256");
    var generated = ChoreoTraj.ASSETS.get(key);
    if (!model.equals(profile.modelChecksum())) {
      throw new IllegalArgumentException("Trajectory model differs from " + profile.id());
    }
    if (generated == null
        || !generated.sha256().equals(checksum)
        || !generated.modelSHA256().equals(profile.modelChecksum())) {
      throw new IllegalArgumentException("Generated Java trajectory index is stale");
    }
    if (!RobotProfile.sha256(data).equals(checksum)) {
      throw new IllegalArgumentException("Trajectory checksum mismatch");
    }
  }

  private static void verifySchema(JsonObject json) {
    var version = json.get("version");
    var trajectory = requiredObject(json, "trajectory");
    if (version == null
        || !version.isJsonPrimitive()
        || !version.getAsJsonPrimitive().isNumber()
        || version.getAsDouble() != 3
        || !requiredString(trajectory, "sampleType").equals("Swerve")) {
      throw new IllegalArgumentException("Unsupported trajectory schema");
    }
    for (var entry : requiredArray(trajectory, "samples")) {
      if (!entry.isJsonObject()) {
        throw new IllegalArgumentException("Expected sample object");
      }
      var sample = entry.getAsJsonObject();
      for (String force : new String[] {"fx", "fy"}) {
        if (requiredArray(sample, force).size() != 4) {
          throw new IllegalArgumentException("FL/FR/BL/BR forces required");
        }
      }
    }
  }

  private static JsonObject requiredObject(JsonObject parent, String field) {
    var value = parent.get(field);
    if (value == null || !value.isJsonObject()) {
      throw new IllegalArgumentException("Expected object: " + field);
    }
    return value.getAsJsonObject();
  }

  private static JsonArray requiredArray(JsonObject parent, String field) {
    var value = parent.get(field);
    if (value == null || !value.isJsonArray()) {
      throw new IllegalArgumentException("Expected array: " + field);
    }
    return value.getAsJsonArray();
  }

  private static String requiredString(JsonObject parent, String field) {
    var value = parent.get(field);
    if (value == null || !value.isJsonPrimitive() || !value.getAsJsonPrimitive().isString()) {
      throw new IllegalArgumentException("Expected string: " + field);
    }
    return value.getAsString();
  }

  public static void validate(Trajectory<SwerveSample> trajectory, RobotProfile profile) {
    if (trajectory.samples().size() < 2) {
      throw new IllegalArgumentException("Empty trajectory");
    }

    // 逐样本检查时序、速度与轮力，事件最后按轨迹有效时间检查。
    double previousTime = -1;
    var model = profile.drive();
    for (var sample : trajectory.samples()) {
      for (double value :
          new double[] {
            sample.t, sample.x, sample.y, sample.heading, sample.vx,
            sample.vy, sample.omega, sample.ax, sample.ay, sample.alpha
          }) {
        if (!Double.isFinite(value)) {
          throw new IllegalArgumentException("Nonfinite sample");
        }
      }

      if (sample.t <= previousTime || previousTime < 0 && sample.t != 0) {
        throw new IllegalArgumentException("Invalid sample time");
      }
      if (previousTime >= 0 && sample.t - previousTime > .1) {
        throw new IllegalArgumentException("Sparse samples");
      }
      previousTime = sample.t;
      if (Math.hypot(sample.vx, sample.vy)
              > Math.min(AutoConstants.MAX_VELOCITY_METERS_PER_SECOND, model.maxVelocity()) + 1e-6
          || Math.hypot(sample.ax, sample.ay)
              > AutoConstants.MAX_ACCELERATION_METERS_PER_SECOND_SQUARED + 1e-6
          || Math.abs(sample.omega) > model.maxOmega()) {
        throw new IllegalArgumentException("Trajectory exceeds calibration limits");
      }

      for (int i = 0; i < 4; i++) {
        double fx = sample.moduleForcesX()[i];
        double fy = sample.moduleForcesY()[i];
        if (!Double.isFinite(fx)
            || !Double.isFinite(fy)
            || Math.hypot(fx, fy) > model.massKg() * 9.81 * model.friction() / 4) {
          throw new IllegalArgumentException("Invalid or infeasible module force");
        }
      }
    }

    double lastEvent = -1;
    for (var event : trajectory.events()) {
      if (!Double.isFinite(event.timestamp)
          || event.timestamp < 0
          || event.timestamp < lastEvent
          || event.timestamp > previousTime
          || event.event.isBlank()) {
        throw new IllegalArgumentException("Invalid event");
      }
      lastEvent = event.timestamp;
    }
  }
}
