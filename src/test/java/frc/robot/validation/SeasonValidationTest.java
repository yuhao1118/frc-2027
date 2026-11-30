// 批量验证两台模型的路径、采样频率、传感器故障与原生回放。
// 显式时间驱动物理真值，量化门槛分别检查跟踪、定位及停车结果。
package frc.robot.validation;

import static org.junit.jupiter.api.Assertions.*;

import choreo.trajectory.*;
import com.google.gson.GsonBuilder;
import frc.robot.commands.auto.*;
import frc.robot.commands.auto.AutoDefinition;
import frc.robot.commands.drive.DriverVelocity;
import frc.robot.config.*;
import frc.robot.config.robots.Profiles;
import frc.robot.controls.DriverControls.DriveRequest;
import frc.robot.controls.DriverIOInputsAutoLogged;
import frc.robot.localization.Localization;
import frc.robot.simulation.*;
import frc.robot.subsystems.drive.*;
import frc.robot.subsystems.vision.*;
import java.nio.file.*;
import java.util.*;
import java.util.concurrent.atomic.AtomicReference;
import org.junit.jupiter.api.*;
import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.wpilog.*;
import org.wpilib.fields.Field;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.*;
import org.wpilib.math.kinematics.*;

/** Explicit-clock integration batch. Ground truth never uses localization or camera estimates. */
@Tag("validation")
class SeasonValidationTest {
  static final Path OUT = Path.of("validation");
  static final List<String> PATHS =
      List.of("straight", "arc", "figure8", "rotateTranslate", "return", "continuous");

  record Metrics(
      String profile,
      String path,
      long seed,
      String scenario,
      boolean vision,
      int controlHz,
      int samplingHz,
      int samples,
      String result,
      double trackingRms,
      double trackingMax,
      double localizationRms,
      double localizationMax,
      double yawRmsDegrees,
      double stopMeters,
      double stopDegrees,
      double p99Millis,
      int overruns,
      int acceptedVision,
      Map<String, Integer> decisions) {}

  static final class ErrorStats {
    int n;
    double squared;

    double max;

    void add(double x) {
      n++;
      squared += x * x;
      max = Math.max(max, Math.abs(x));
    }

    double rms() {
      return Math.sqrt(squared / Math.max(1, n));
    }
  }

  static final class CaptureIO implements DriveIO {
    final DriveIO delegate;
    final DriveIOInputsAutoLogged raw = new DriveIOInputsAutoLogged();
    ChassisVelocities output = new ChassisVelocities();
    final SwerveDriveKinematics kinematics;

    CaptureIO(DriveIO delegate, RobotProfile p) {
      this.delegate = delegate;
      kinematics = new SwerveDriveKinematics(p.drive().moduleTranslations());
    }

    @Override
    public void updateInputs(DriveIOInputs in) {
      delegate.updateInputs(raw);
      var table = new LogTable(0);
      raw.toLog(table);
      // IO input types are generated at exactly the production boundary.
      ((DriveIOInputsAutoLogged) in).fromLog(table);
    }

    @Override
    public void setModuleTargets(SwerveModuleVelocity[] states, double[] x, double[] y) {
      output = kinematics.toChassisVelocities(states);
      delegate.setModuleTargets(states, x, y);
    }

    @Override
    public void stop() {
      output = new ChassisVelocities();
      delegate.stop();
    }

    @Override
    public void close() {
      delegate.close();
    }
  }

  static final class CaptureVision implements VisionIO {
    final VisionIO delegate;
    final VisionIOInputsAutoLogged raw = new VisionIOInputsAutoLogged();

    CaptureVision(VisionIO delegate) {
      this.delegate = delegate;
    }

    @Override
    public void updateInputs(VisionIOInputs in) {
      delegate.updateInputs(raw);
      var table = new LogTable(0);
      raw.toLog(table);
      ((VisionIOInputsAutoLogged) in).fromLog(table);
    }

    @Override
    public void close() {
      delegate.close();
    }
  }

  @BeforeAll
  static void setup() throws Exception {
    assertTrue(HAL.initialize());
    Files.createDirectories(OUT.resolve("logs"));
    Files.createDirectories(OUT.resolve("traces"));
  }

  static List<AutoSequence.Segment> segments(Trajectory<SwerveSample> t, String path) {
    return AutoDefinition.segments(t, path.equals("continuous"));
  }

  static Metrics run(
      RobotProfile p,
      String path,
      long seed,
      String scenario,
      boolean withVision,
      int controlHz,
      int samplingHz,
      SensorFaults faults,
      boolean saveLog)
      throws Exception {
    // 真值、采样与融合分别装配，日志保留每阶段的原始输入。
    var t = new TrajectoryRepository(p).load(path);
    var clock = new AtomicReference<>(0.0);
    var world = new PhysicsWorld(p, seed);
    world.place(t.getInitialPose(false).orElseThrow(), 0);
    world.setFaults(faults);
    var io = new CaptureIO(new DriveIOSim(world, p, clock::get, samplingHz), p);
    var field = Field.loadFromFile(Path.of("src/main/deploy").resolve(p.fieldLayout()));
    var decisions = new TreeMap<String, Integer>();
    var tracking = new ErrorStats();
    var localization = new ErrorStats();
    var yaw = new ErrorStats();
    var durations = new ArrayList<Long>();
    String key = p.id() + "-" + path + "-" + scenario + "-" + seed;
    WPILOGWriter writer =
        saveLog
            ? new WPILOGWriter(
                OUT.resolve("logs").resolve(key + ".wpilog").toString(),
                WPILOGWriter.AdvantageScopeOpenBehavior.NEVER)
            : null;
    if (writer != null) {
      writer.start();
    }

    var trace =
        new StringBuilder(
            "t,targetX,targetY,truthX,truthY,fusedX,fusedY,odomX,odomY,trackingMeters,localizationMeters,battery,loopMillis\n");
    try (var drive =
        new Drive(
            io,
            p,
            clock::get,
            () -> false,
            1.0 / controlHz,
            Localization.FusionParameters.defaults())) {
      VisionIO cameraIO = new VisionIO() {};
      if (withVision) {
        cameraIO =
            new VisionIOPhotonVisionSim(
                p, field, world, clock::get, drive.localization()::sampleHeading, seed);
      }
      var vio = new CaptureVision(cameraIO);
      try (var vision =
          new Vision(
              vio,
              Optional.of(VisionField.fromField(field)),
              v -> decisions.merge(drive.localization().observe(v, false), 1, Integer::sum),
              clock::get)) {
        var c =
            new AutoSequence(
                drive, segments(t, path), clock::get, () -> Optional.of(false), true, Map.of());
        var table = metadata(p);
        table.put("RealMetadata/RunKind", "auto");
        table.put("RealMetadata/Path", path);

        // 启动周期也写入源日志，自动开始只重置估计器而不搬动物理真值。
        clock.set(1.0 / controlHz);
        drive.readInputs();
        vision.updateInputs();
        drive.updateLocalization();
        c.initialize();
        if (writer != null) {
          writeCycle(writer, table, clock.get(), io, vio, drive, c, true);
        }
        double start = clock.get();

        for (int step = 0; step < (t.getTotalTime() + 1.3) * controlHz && !c.isFinished(); step++) {
          clock.set(clock.get() + 1.0 / controlHz);
          long began = System.nanoTime();
          drive.readInputs();
          vision.updateInputs();
          drive.updateLocalization();
          c.execute();
          long duration = System.nanoTime() - began;
          durations.add(duration);

          // 跟踪误差比较目标与真值，定位误差比较估计与真值。
          var target =
              t.sampleAt(Math.min(clock.get() - start, t.getTotalTime()), false)
                  .orElseThrow()
                  .getPose();
          double te = world.pose().getTranslation().getDistance(target.getTranslation());
          double le = world.pose().getTranslation().getDistance(drive.getPose().getTranslation());
          tracking.add(te);
          localization.add(le);
          yaw.add(world.pose().getRotation().minus(drive.getRotation()).getDegrees());
          if (saveLog) {
            var truth = world.pose();
            var fused = drive.getPose();
            var odo = drive.localization().odometryPose();
            trace.append(
                String.format(
                    Locale.ROOT,
                    "%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f%n",
                    clock.get(),
                    target.getX(),
                    target.getY(),
                    truth.getX(),
                    truth.getY(),
                    fused.getX(),
                    fused.getY(),
                    odo.getX(),
                    odo.getY(),
                    te,
                    le,
                    world.batteryVolts(),
                    duration / 1e6));
            table.put("RealOutputs/Simulation/GroundTruth", truth);
            table.put("RealOutputs/Auto/TargetPose", target);
            writeCycle(writer, table, clock.get(), io, vio, drive, c, false);
          }
        }

        // 结束后保存终止周期，性能与停点精度分开汇总。
        var result = c.result();
        c.end(false);
        var end = t.getFinalPose(false).orElseThrow();
        Collections.sort(durations);
        int overruns = (int) durations.stream().filter(n -> n > 1e9 / controlHz).count();
        if (saveLog) {
          Files.writeString(OUT.resolve("traces").resolve(key + ".csv"), trace);
        }
        if (writer != null) {
          table.setTimestamp(table.getTimestamp() + 10_000_000L);
          table.put("Harness/Terminal", "End of finite validation run");
          writer.putTable(LogTable.clone(table));
        }
        return new Metrics(
            p.id(),
            path,
            seed,
            scenario,
            withVision,
            controlHz,
            samplingHz,
            tracking.n,
            result.name(),
            tracking.rms(),
            tracking.max,
            localization.rms(),
            localization.max,
            yaw.rms(),
            world.pose().getTranslation().getDistance(end.getTranslation()),
            Math.abs(world.pose().getRotation().minus(end.getRotation()).getDegrees()),
            durations.get(
                    Math.min(durations.size() - 1, (int) Math.ceil(durations.size() * .99) - 1))
                / 1e6,
            overruns,
            decisions.getOrDefault("Accepted", 0),
            decisions);
      }
    } finally {
      if (writer != null) {
        writer.end();
      }
    }
  }

  static LogTable metadata(RobotProfile p) {
    var table = new LogTable(0);
    String team = "0";
    if (p.id().equals("6766-A")) {
      team = "6766";
    }
    table.put("RealMetadata/RobotTeam", team);
    table.put("RealMetadata/RobotProfile", p.json());
    table.put("RealMetadata/RobotProfileSHA256", p.checksum());
    table.put("RealMetadata/CalibrationVersion", p.calibrationVersion());
    table.put(
        "RealMetadata/ValidationBoundary",
        "Production raw IO and actual PhotonVision; explicit clock");
    return table;
  }

  static void writeCycle(
      WPILOGWriter writer,
      LogTable table,
      double now,
      CaptureIO io,
      CaptureVision vio,
      Drive drive,
      AutoSequence command,
      boolean initialize) {
    table.setTimestamp(Math.round(now * 1e9));
    io.raw.toLog(table.getSubtable("Drive/State"));
    vio.raw.toLog(table.getSubtable("Vision/Frames"));
    table.put("Runtime/Clock/TimestampSeconds", now);
    table.put("Runtime/Clock/Disabled", false);
    table.put("Harness/Initialize", initialize);
    table.put("RealOutputs/Localization/FusedPose", drive.getPose());
    table.put("RealOutputs/Localization/OdometryOnly", drive.localization().odometryPose());
    table.put("RealOutputs/Drive/ExecutableVelocity", io.output);
    table.put("RealOutputs/Auto/Result", command.result().name());
    writer.putTable(LogTable.clone(table));
  }

  static SensorFaults fault(String name) {
    var n = SensorFaults.nominal();
    return switch (name) {
      case "lowVoltage" -> new SensorFaults(1, .0003, 0, 7, 1, false, false, false, .06, 0, 0, 1.5);
      case "delayDropOutlier" ->
          new SensorFaults(1, .0003, 0, 12.5, 1, false, false, false, .25, .25, .2, 1.5);
      case "radius" ->
          new SensorFaults(1.05, .0003, 0, 12.5, 1, false, false, false, .06, 0, 0, 1.5);
      case "disconnect" ->
          new SensorFaults(1, .0003, 0, 12.5, 1, true, false, false, .06, 0, 0, 1.5);
      case "gyroDisconnect" ->
          new SensorFaults(1, .0003, 0, 12.5, 1, false, true, false, .06, 0, 0, 1.5);
      default -> n;
    };
  }

  @Test
  void batch() throws Exception {
    // 标称、故障和频率对照独立分组，故障样本不混入标称精度门槛。
    var results = new ArrayList<Metrics>();
    for (var p : List.of(Profiles.primary(), Profiles.secondary())) {
      for (boolean vision : List.of(false, true)) {
        for (long seed = 1; seed <= 10; seed++) {
          for (String path : PATHS) {
            results.add(
                run(
                    p,
                    path,
                    seed,
                    "nominal",
                    vision,
                    100,
                    250,
                    SensorFaults.nominal(),
                    seed == 1 && vision));
          }
        }
        System.out.println("Finished " + p.id() + " vision=" + vision);
      }

      for (String f :
          List.of("lowVoltage", "delayDropOutlier", "radius", "disconnect", "gyroDisconnect")) {
        results.add(run(p, "straight", 42, f, true, 100, 250, fault(f), true));
      }
      results.add(
          run(
              p,
              "visionBlindSpot",
              42,
              "visionBlindSpot",
              true,
              100,
              250,
              SensorFaults.nominal(),
              true));

      for (int control : List.of(50, 100)) {
        for (int sampling : List.of(100, 250)) {
          for (String path : PATHS) {
            results.add(
                run(
                    p,
                    path,
                    21,
                    "frequency",
                    true,
                    control,
                    sampling,
                    SensorFaults.nominal(),
                    false));
          }
        }
      }
    }

    // 全部原始结果先落盘，失败时仍能定位具体模型、路径与种子。
    Files.writeString(
        OUT.resolve("batch.json"),
        new GsonBuilder().setPrettyPrinting().create().toJson(results) + "\n");
    var failures = new ArrayList<String>();
    for (var m : results) {
      if (!m.scenario().equals("nominal")) {
        continue;
      }
      if (!m.result().equals("SUCCESS")
          || m.trackingRms() > .08
          || m.trackingMax() > .2
          || m.stopMeters() > .05
          || m.stopDegrees() > 2
          || m.vision()
              && (m.localizationRms() > .03
                  || m.localizationMax() > .08
                  || m.yawRmsDegrees() > 1)) {
        failures.add(
            m.profile() + "/" + m.path() + "/" + m.seed() + "/vision=" + m.vision() + ":" + m);
      }
    }
    assertTrue(failures.isEmpty(), String.join("\n", failures));
    assertTrue(
        results.stream()
            .filter(m -> m.scenario().contains("Disconnect") || m.scenario().equals("disconnect"))
            .allMatch(m -> m.result().equals("FAULT")));
  }

  @Test
  void scriptedManualProducesRawDriverAndMotionLogsForBothProfiles() throws Exception {
    // 分阶段记录驾驶输入，断连后必须通过同一生产控制流程停车。
    for (var p : List.of(Profiles.primary(), Profiles.secondary())) {
      var clock = new AtomicReference<>(0.0);
      var world = new PhysicsWorld(p, 6766);
      world.place(new Pose2d(2, 2, Rotation2d.ZERO), 0);
      var io = new CaptureIO(new DriveIOSim(world, p, clock::get), p);
      var field = Field.loadFromFile(Path.of("src/main/deploy").resolve(p.fieldLayout()));
      var writer =
          new WPILOGWriter(
              OUT.resolve("logs").resolve(p.id() + "-manual.wpilog").toString(),
              WPILOGWriter.AdvantageScopeOpenBehavior.NEVER);
      writer.start();
      var table = metadata(p);
      table.put("RealMetadata/RunKind", "manual");
      try (var drive = new Drive(io, p, clock::get, () -> false)) {
        var vio =
            new CaptureVision(
                new VisionIOPhotonVisionSim(
                    p, field, world, clock::get, drive.localization()::sampleHeading, 6766));
        try (var vision =
            new Vision(
                vio,
                Optional.of(VisionField.fromField(field)),
                v -> drive.localization().observe(v, false),
                clock::get)) {
          var driver = new DriverIOInputsAutoLogged();
          for (int i = 0; i < 800; i++) {
            clock.set((i + 1) * .01);
            drive.readInputs();
            vision.updateInputs();
            drive.updateLocalization();
            if (i == 0) {
              drive.resetPose(world.pose());
            }

            driver.connected = i < 600;
            driver.allianceKnown = true;
            driver.forward = -.25;
            driver.left = 0;
            if (i < 200) {
              driver.forward = .35;
            } else if (i < 400) {
              driver.forward = 0;
              driver.left = .3;
            }
            driver.turn = 0;
            if (i < 600) {
              driver.turn = .12;
            }
            driver.robotRelative = i >= 400;
            driver.slow = i >= 400;
            var r =
                new DriveRequest(
                    driver.connected,
                    driver.forward,
                    driver.left,
                    driver.turn,
                    driver.robotRelative,
                    driver.slow,
                    Rotation2d.ZERO);
            if (DriverVelocity.valid(r)) {
              drive.runVelocity(DriverVelocity.robotRelative(r, p, drive.getRotation()));
            } else {
              drive.stop();
            }

            // 源日志记录真实使用的输入与输出，供无物理 IO 的原生回放比较。
            table.setTimestamp(Math.round(clock.get() * 1e9));
            io.raw.toLog(table.getSubtable("Drive/State"));
            vio.raw.toLog(table.getSubtable("Vision/Frames"));
            driver.toLog(table.getSubtable("Driver"));
            table.put("Runtime/Clock/TimestampSeconds", clock.get());
            table.put("Runtime/Clock/Disabled", false);
            table.put("Harness/Initialize", i == 0);
            table.put("RealOutputs/Localization/FusedPose", drive.getPose());
            table.put("RealOutputs/Drive/ExecutableVelocity", io.output);
            table.put("RealOutputs/Simulation/GroundTruth", world.pose());
            writer.putTable(LogTable.clone(table));
          }

          assertTrue(world.pose().getTranslation().getDistance(new Translation2d(2, 2)) > .3);
          assertTrue(Math.hypot(world.velocity().vx, world.velocity().vy) < .1);
          table.setTimestamp(table.getTimestamp() + 10_000_000L);
          table.put("Harness/Terminal", "End of finite validation run");
          writer.putTable(LogTable.clone(table));
        }
      } finally {
        writer.end();
      }
    }
  }
}
