// 只读分析原生日志，导出参数、传感器统计与关键区间 CSV。
// 实车无物理真值时不伪造定位误差，分析失败保持可见。
package frc.robot.telemetry;

import com.google.gson.GsonBuilder;
import frc.robot.config.*;
import frc.robot.subsystems.drive.DriveIOInputsAutoLogged;
import frc.robot.subsystems.vision.*;
import java.io.IOException;
import java.nio.file.*;
import java.util.*;
import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.wpilog.WPILOGReader;
import org.wpilib.fields.Field;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose2d;

/**
 * Read-only native WPILOG analysis with explicit interval, raw sample statistics and calibration
 * evidence.
 */
public final class LogAnalysis {
  private LogAnalysis() {}

  private static final class Stats {
    int count;
    double sum;

    double squared;

    double max;

    void add(double value) {
      if (!Double.isFinite(value)) {
        return;
      }
      count++;
      sum += value;
      squared += value * value;
      max = Math.max(max, Math.abs(value));
    }

    Map<String, Object> report() {
      double mean = 0;
      double rms = 0;
      if (count > 0) {
        mean = sum / count;
        rms = Math.sqrt(squared / count);
      }
      return Map.of("samples", count, "mean", mean, "rms", rms, "maxAbsolute", max);
    }
  }

  private static final class Regression {
    int n;
    double x;

    double y;

    double xx;

    double xy;

    void add(double a, double b) {
      n++;
      x += a;
      y += b;
      xx += a * a;
      xy += a * b;
    }

    Map<String, Object> report() {
      double denominator = n * xx - x * x;
      boolean valid = n >= 30 && denominator > .01;
      double slope = 0;
      double intercept = 0;
      if (valid) {
        slope = (n * xy - x * y) / denominator;
        intercept = (y - slope * x) / n;
      }
      return Map.of(
          "samples",
          n,
          "valid",
          valid,
          "rotorRotationsPerSteerRotation",
          slope,
          "interceptRotations",
          intercept);
    }
  }

  public static void main(String[] args) throws Exception {
    if (args.length < 2) {
      throw new IllegalArgumentException(
          "LogAnalysis <source.wpilog> <output-dir> [start-seconds] [end-seconds]");
    }
    if (!HAL.initialize()) {
      throw new IllegalStateException("HAL");
    }

    // 从源日志恢复模型，分析区间和场地布局在读取样本前确定。
    var identity = Startup.readReplayIdentity(args[0]);
    var profile = identity.profile().orElseThrow();
    var out = Path.of(args[1]);
    Files.createDirectories(out);
    var arguments = new ToolArguments(args);
    double start = arguments.decimal(2, Double.NEGATIVE_INFINITY);
    double end = arguments.decimal(3, Double.POSITIVE_INFINITY);
    if (Double.isNaN(start) || Double.isNaN(end) || start > end) {
      throw new IllegalArgumentException("Interval");
    }
    var field =
        VisionField.fromField(
            Field.loadFromFile(Path.of("src/main/deploy").resolve(profile.fieldLayout())));
    var analysis = new AnalysisAccumulator(profile, field);

    var reader = new WPILOGReader(args[0]);
    reader.start();
    var table = new LogTable(0);
    while (reader.updateTable(table)) {
      double now = table.get("Runtime/Clock/TimestampSeconds", table.getTimestamp() / 1e9);
      if (now >= start && now <= end) {
        analysis.accept(table, now);
      }
    }

    analysis.write(args[0], out);
  }

  /** 聚合状态聚在一起；每个阶段负责一类证据。 */
  private static final class AnalysisAccumulator {
    private final RobotProfile profile;
    private final VisionField field;
    private final DriveIOInputsAutoLogged raw = new DriveIOInputsAutoLogged();
    private final VisionIOInputsAutoLogged frames = new VisionIOInputsAutoLogged();
    private final Stats tracking = new Stats();
    private final Stats localization = new Stats();
    private final Stats battery = new Stats();
    private final Stats sampleAge = new Stats();
    private final Stats captureAge = new Stats();
    private final Stats skew = new Stats();
    private final TreeMap<String, Integer> reasons = new TreeMap<>();
    private final TreeMap<String, Integer> results = new TreeMap<>();
    private final TreeMap<String, Integer> publishedDecisions = new TreeMap<>();
    private final TreeMap<String, Integer> fusionDecisions = new TreeMap<>();
    private final Stats moduleError = new Stats();
    private final Stats executableDelta = new Stats();
    private final ArrayList<Map<String, Object>> windows = new ArrayList<>();
    private final Regression[] regressions =
        new Regression[] {new Regression(), new Regression(), new Regression(), new Regression()};
    private final StringBuilder csv =
        new StringBuilder(
            "t,truthX,truthY,fusedX,fusedY,trackingMeters,localizationMeters,vx,vy,omega,battery,rawSamples,dropped,failedDaqs,hasTruth,hasTarget\n");
    private final StringBuilder frameCsv =
        new StringBuilder(
            "now,camera,sequence,capture,publish,solve,tags,distance,ambiguity,decision\n");
    private double first;
    private double last;
    private int cycles;
    private int samples;
    private int invalid;

    AnalysisAccumulator(RobotProfile profile, VisionField field) {
      this.profile = profile;
      this.field = field;
    }

    void accept(LogTable table, double now) {
      if (cycles == 0) {
        first = now;
      }
      last = now;
      cycles++;
      raw.fromLog(table.getSubtable("Drive/State"));
      frames.fromLog(table.getSubtable("Vision/Frames"));
      var metrics = measureExecution(table);
      measureRawSamples(now);
      measurePoses(table, now, metrics);
      countDecisions(table);
      measureFrames(now);
      fitCoupling(table);
    }

    private record ExecutionMetrics(double moduleMax, double requestDelta) {}

    private ExecutionMetrics measureExecution(LogTable table) {
      double moduleMax = 0;
      if (raw.moduleTargets.length == 4 && raw.moduleVelocities.length == 4) {
        for (int m = 0; m < 4; m++) {
          double e = Math.abs(raw.moduleTargets[m].velocity - raw.moduleVelocities[m].velocity);
          moduleError.add(e);
          moduleMax = Math.max(moduleMax, e);
        }
      }
      var requested = table.get("RealOutputs/Drive/RequestedVelocity", raw.velocity);
      var executed = table.get("RealOutputs/Drive/ExecutableVelocity", raw.velocity);
      double delta = Math.hypot(requested.vx - executed.vx, requested.vy - executed.vy);
      executableDelta.add(delta);
      return new ExecutionMetrics(moduleMax, delta);
    }

    private void measureRawSamples(double now) {
      samples += raw.sampleTimestamps.length;
      for (int i = 0; i < raw.sampleTimestamps.length; i++) {
        sampleAge.add(now - raw.sampleTimestamps[i]);
        if (i >= raw.sampleValid.length || !raw.sampleValid[i]) {
          invalid++;
        }
        if (raw.sampleSignalTimestamps.length == raw.sampleTimestamps.length * 9) {
          double min = Double.POSITIVE_INFINITY;
          double max = Double.NEGATIVE_INFINITY;
          for (int k = i * 9; k < i * 9 + 9; k++) {
            min = Math.min(min, raw.sampleSignalTimestamps[k]);
            max = Math.max(max, raw.sampleSignalTimestamps[k]);
          }
          skew.add(max - min);
        }
      }
    }

    private void measurePoses(LogTable table, double now, ExecutionMetrics metrics) {
      var fused = table.get("RealOutputs/Localization/FusedPose", Pose2d.ZERO);
      var truth = poseIfLogged(table, "Simulation/GroundTruth");
      var target = poseIfLogged(table, "Auto/TargetPose");
      var errors = new PoseErrors(fused, truth, target);
      errors.tracking().ifPresent(tracking::add);
      errors.localization().ifPresent(localization::add);
      if (errors.tracking().isPresent()
          && errors.tracking().getAsDouble() > .08
          && windows.size() < 200) {
        double te = errors.tracking().getAsDouble();
        double le = errors.localization().orElseThrow();
        windows.add(
            Map.of(
                "timestampSeconds",
                now,
                "trackingMeters",
                te,
                "localizationMeters",
                le,
                "moduleVelocityMaxError",
                metrics.moduleMax(),
                "requestToExecutableDelta",
                metrics.requestDelta(),
                "nextInspection",
                inspection(metrics, le)));
      }
      appendCycle(now, errors);
    }

    private void countDecisions(LogTable table) {
      for (String decision : table.get("RealOutputs/Vision/Decisions", new String[0])) {
        publishedDecisions.merge(
            decision.substring(decision.lastIndexOf(':') + 1), 1, Integer::sum);
      }
      for (var camera : profile.cameras()) {
        String decision =
            table.get("RealOutputs/Localization/Vision/" + camera.name() + "/Decision", "");
        if (!decision.isEmpty()) {
          fusionDecisions.merge(camera.name() + ":" + decision, 1, Integer::sum);
        }
      }
      battery.add(raw.batteryVolts);
      String result =
          table.get("RealOutputs/Auto/Result", table.get("RealOutputs/Calibration/Result", ""));
      if (!result.isEmpty()) {
        results.merge(result, 1, Integer::sum);
      }
    }

    private void measureFrames(double now) {
      for (String json : frames.frames) {
        var parsed = parseFrame(json);
        if (parsed.isEmpty()) {
          reasons.merge("Malformed", 1, Integer::sum);
          continue;
        }

        // 帧质量与曝光延迟独立统计，原始帧不会改变定位结果。
        var f = parsed.get();
        String decision = f.rejection(field, now);
        if (decision.isEmpty()) {
          decision = "FrameValid";
        }
        reasons.merge(decision, 1, Integer::sum);
        captureAge.add(now - f.captureTime());

        frameCsv.append(
            String.format(
                Locale.ROOT,
                "%.9f,%s,%d,%.9f,%.9f,%s,%d,%.9f,%.9f,%s%n",
                now,
                f.camera(),
                f.sequence(),
                f.captureTime(),
                f.publishTime(),
                f.solve(),
                f.tagIds().length,
                f.distance(),
                f.ambiguity(),
                decision));
      }
    }

    private static Optional<CameraFrame> parseFrame(String json) {
      try {
        return Optional.of(CameraFrame.fromJson(json));
      } catch (IllegalArgumentException e) {
        return Optional.empty();
      }
    }

    private void fitCoupling(LogTable table) {
      // 耦合拟合仅在转向电压辨识且底盘静止时有意义。
      if (table.get("RealOutputs/SysId/Steer", false)
          && !table.get("RealOutputs/SysId/State", "none").equals("none")
          && Math.hypot(raw.velocity.vx, raw.velocity.vy) < .05
          && Math.abs(raw.velocity.omega) < .1
          && raw.connected
          && raw.odometryValid
          && !raw.deviceReset) {
        for (int i = 0; i < raw.sampleTimestamps.length; i++) {
          if (i < raw.sampleValid.length
              && raw.sampleValid[i]
              && i < raw.sampleRawValid.length
              && raw.sampleRawValid[i]
              && raw.sampleSteerRotations.length == raw.sampleTimestamps.length * 4
              && raw.sampleDriveRotorRotations.length == raw.sampleTimestamps.length * 4) {
            for (int m = 0; m < 4; m++) {
              regressions[m].add(
                  raw.sampleSteerRotations[i * 4 + m], raw.sampleDriveRotorRotations[i * 4 + m]);
            }
          }
        }
      }
    }

    private void appendCycle(double now, PoseErrors errors) {
      var fused = errors.fused();
      csv.append(
          String.format(
              Locale.ROOT,
              "%.9f,%s,%s,%.9f,%.9f,%s,%s,%.9f,%.9f,%.9f,%.9f,%d,%d,%d,%b,%b%n",
              now,
              errors.truth().map(p -> number(p.getX())).orElse(""),
              errors.truth().map(p -> number(p.getY())).orElse(""),
              fused.getX(),
              fused.getY(),
              number(errors.tracking()),
              number(errors.localization()),
              raw.velocity.vx,
              raw.velocity.vy,
              raw.velocity.omega,
              raw.batteryVolts,
              raw.sampleTimestamps.length,
              raw.droppedSamples,
              raw.failedDaqs,
              errors.truth().isPresent(),
              errors.target().isPresent()));
    }

    private Map<String, Object> report(String source) {
      var report = new LinkedHashMap<String, Object>();
      report.put("source", Path.of(source).toAbsolutePath().toString());
      report.put("profile", profile);
      report.put("profileSHA256", profile.checksum());
      report.put("cycles", cycles);
      report.put("rawSamples", samples);
      report.put("invalidSamples", invalid);
      report.put("firstSeconds", first);
      report.put("lastSeconds", last);
      report.put("trackingMeters", tracking.report());
      report.put("localizationMeters", localization.report());
      report.put("batteryVolts", battery.report());
      report.put("sampleAgeSeconds", sampleAge.report());
      report.put("signalSkewSeconds", skew.report());
      report.put("captureAgeSeconds", captureAge.report());
      report.put("frameValidation", reasons);
      report.put("publishedFrameDecisions", publishedDecisions);
      report.put("fusionDecisionCycleCounts", fusionDecisions);
      report.put("moduleVelocityErrorMetersPerSecond", moduleError.report());
      report.put("requestToExecutableDeltaMetersPerSecond", executableDelta.report());
      report.put("trackingInspectionSamples", windows);
      report.put("resultCycleCounts", results);
      report.put("couplingFits", Arrays.stream(regressions).map(Regression::report).toList());
      report.put(
          "interpretation",
          "Errors require logged independent ground truth. FrameValid is frame filtering, not fusion acceptance. Persisted decisions count cycles; Vision/Decisions counts actual frames. Inspection samples are triage cues, not proven causes. Startup/disabled samples are included unless interval is specified. No calibration is saved automatically.");
      return report;
    }

    void write(String source, Path out) throws IOException {
      Files.writeString(
          out.resolve("summary.json"),
          new GsonBuilder().setPrettyPrinting().create().toJson(report(source)) + "\n");
      Files.writeString(out.resolve("interval.csv"), csv);
      Files.writeString(out.resolve("frames.csv"), frameCsv);
      System.out.println(
          "Analyzed " + cycles + " cycles / " + samples + " raw samples into " + out);
    }
  }

  private record PoseErrors(Pose2d fused, Optional<Pose2d> truth, Optional<Pose2d> target) {
    OptionalDouble tracking() {
      if (truth.isEmpty() || target.isEmpty()) {
        return OptionalDouble.empty();
      }
      return OptionalDouble.of(
          truth.get().getTranslation().getDistance(target.get().getTranslation()));
    }

    OptionalDouble localization() {
      if (truth.isEmpty()) {
        return OptionalDouble.empty();
      }
      return OptionalDouble.of(truth.get().getTranslation().getDistance(fused.getTranslation()));
    }
  }

  private static Optional<Pose2d> poseIfLogged(LogTable table, String key) {
    if (!table.getAll(false).containsKey("/RealOutputs/" + key)) {
      return Optional.empty();
    }
    return Optional.of(table.get("RealOutputs/" + key, Pose2d.ZERO));
  }

  private static String number(OptionalDouble value) {
    if (value.isEmpty()) {
      return "";
    }
    return number(value.getAsDouble());
  }

  private static String number(double value) {
    return String.format(Locale.ROOT, "%.9f", value);
  }

  private static String inspection(
      AnalysisAccumulator.ExecutionMetrics metrics, double localizationError) {
    if (metrics.requestDelta() > .2) {
      return "Constraint/model";
    }
    if (localizationError > .03) {
      return "Localization/time/radius";
    }
    if (metrics.moduleMax() > .2) {
      return "Module execution";
    }
    return "Trajectory feedback";
  }
}
