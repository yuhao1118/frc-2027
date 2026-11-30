// 用显式周期时钟回放批量验证日志，并比较定位、控制和驾驶状态。
// 原始输入由 AdvantageKit 替换，回放不创建物理仿真 IO。
package frc.robot.telemetry;

import com.google.gson.GsonBuilder;
import frc.robot.commands.auto.*;
import frc.robot.commands.drive.DriverVelocity;
import frc.robot.config.*;
import frc.robot.controls.DriverControls;
import frc.robot.controls.DriverIO;
import frc.robot.localization.Localization;
import frc.robot.subsystems.drive.*;
import frc.robot.subsystems.vision.*;
import java.io.IOException;
import java.nio.file.*;
import java.util.*;
import org.littletonrobotics.junction.*;
import org.littletonrobotics.junction.wpilog.*;
import org.wpilib.fields.Field;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.*;
import org.wpilib.math.kinematics.*;

/** 有限原生 AdvantageKit 回放；用生产 Logger.processInputs，无物理 IO。 */
public final class ReplayRunner {
  private ReplayRunner() {}

  private static final class Source implements LogReplaySource {
    final WPILOGReader reader;
    LogTable original;

    Source(String path) {
      reader = new WPILOGReader(path);
    }

    @Override
    public void start() {
      reader.start();
    }

    @Override
    public boolean updateTable(LogTable table) {
      boolean more = reader.updateTable(table);
      original = LogTable.clone(table);
      return more;
    }
  }

  public static void main(String[] args) throws Exception {
    if (args.length < 2) {
      throw new IllegalArgumentException(
          "ReplayRunner <source.wpilog> <output-dir> [vision-scale]");
    }
    if (!HAL.initialize()) {
      throw new IllegalStateException("HAL");
    }

    // 源身份、融合倍率和实际日志周期在启动 Logger 前确定。
    var identity = Startup.readReplayIdentity(args[0]);
    var p = identity.profile().orElseThrow();
    var destination = Path.of(args[1]);
    Files.createDirectories(destination);
    double scale = new ToolArguments(args).decimal(2, 1);
    // 用 Logger 同款 reader 计数，源日志还有一个独立终止周期。
    int cycles = FiniteRobotReplay.countCycles(args[0]);
    if (cycles < 2) {
      throw new IllegalArgumentException("Source lacks raw finite run");
    }

    var source = new Source(args[0]);
    configureLogger(identity, args[0], destination, scale, source);
    Comparison comparison;
    try {
      comparison = runCycles(source, p, scale, cycles);
    } finally {
      Logger.end();
    }

    var summary = comparison.summary(p, cycles, scale);
    Files.writeString(
        destination.resolve("summary.json"),
        new GsonBuilder().setPrettyPrinting().create().toJson(summary) + "\n");
    Files.writeString(destination.resolve("comparison.csv"), comparison.csv);
    comparison.validate(scale, summary);
    System.out.println(summary);
  }

  private static void configureLogger(
      RuntimeIdentity identity, String path, Path destination, double scale, Source source) {
    Logger.AdvancedHooks.disableRobotBaseCheck();
    Logger.disableConsoleCapture();
    Logger.setReplaySource(source);
    new Startup(identity, path).recordMetadata();
    Logger.recordMetadata("ReplayVisionScale", Double.toString(scale));
    Logger.addDataReceiver(
        new WPILOGWriter(
            destination.resolve("replayed.wpilog").toString(),
            WPILOGWriter.AdvantageScopeOpenBehavior.NEVER));
    Logger.start();
  }

  private static Comparison runCycles(Source source, RobotProfile p, double scale, int cycles)
      throws IOException {
    var clock = new LoopClock();
    var io = new OutputIO(p);
    var field = Field.loadFromFile(Path.of("src/main/deploy").resolve(p.fieldLayout()));
    var comparison = new Comparison();
    String run = source.original.get("RealMetadata/RunKind", "auto");
    String path = source.original.get("RealMetadata/Path", "straight");

    // 回放装配空 IO，只由 processInputs 恢复原始输入，不启动物理世界。
    try (var drive =
            new Drive(
                io,
                p,
                clock::now,
                clock::disabled,
                .01,
                new Localization.FusionParameters(.08, .04, scale));
        var vision =
            new Vision(
                new VisionIO() {},
                Optional.of(VisionField.fromField(field)),
                v -> drive.localization().observe(v, false),
                clock::now)) {
      try (var playback = playback(run, path, drive, clock)) {

        // 周期顺序与生产一致，比较发生在输入、融合和控制全部完成之后。
        for (int i = 0; i < cycles; i++) {
          if (i > 0) {
            Logger.AdvancedHooks.invokePeriodicBeforeUser();
          }
          clock.update();
          drive.readInputs();
          vision.updateInputs();
          drive.updateLocalization();
          playback.execute(source.original);
          comparison.accept(source.original, drive, io.output, clock.now(), playback.result());
          Logger.AdvancedHooks.invokePeriodicAfterUser(0, 0);
        }
      }
    }
    return comparison;
  }

  private interface Playback extends AutoCloseable {
    void execute(LogTable original);

    default Optional<String> result() {
      return Optional.empty();
    }

    @Override
    default void close() {}
  }

  private static Playback playback(String run, String path, Drive drive, LoopClock clock) {
    // 自动重建轨迹生命周期，手动重建驾驶输入；两者共用回放时钟。
    if (run.equals("auto")) {
      var trajectory = new TrajectoryRepository(drive.profile()).load(path);
      var segments = AutoDefinition.segments(trajectory, path.equals("continuous"));
      var auto =
          new AutoSequence(drive, segments, clock::now, () -> Optional.of(false), true, Map.of());
      return new Playback() {
        public void execute(LogTable original) {
          if (original.get("Harness/Initialize", false)) {
            auto.initialize();
          } else {
            auto.execute();
          }
        }

        public Optional<String> result() {
          return Optional.of(auto.result().name());
        }

        public void close() {
          auto.end(false);
        }
      };
    }

    var controls = new DriverControls(new DriverIO() {});
    return new Playback() {
      public void execute(LogTable original) {
        if (original.get("Harness/Initialize", false)) {
          drive.resetPose(original.get("RealOutputs/Simulation/GroundTruth", Pose2d.ZERO));
        }
        controls.update();
        var request = controls.driveRequest();
        if (DriverVelocity.valid(request)) {
          drive.runVelocity(
              DriverVelocity.robotRelative(request, drive.profile(), drive.getRotation()));
        } else {
          drive.stop();
        }
      }
    };
  }

  private static final class OutputIO implements DriveIO {
    private final SwerveDriveKinematics kinematics;
    private ChassisVelocities output = new ChassisVelocities();

    OutputIO(RobotProfile profile) {
      kinematics = new SwerveDriveKinematics(profile.drive().moduleTranslations());
    }

    public void setModuleTargets(SwerveModuleVelocity[] states, double[] x, double[] y) {
      output = kinematics.toChassisVelocities(states);
    }

    public void stop() {
      output = new ChassisVelocities();
    }
  }

  private static final class Comparison {
    private double maxPoseDelta;
    private double maxVelocityDelta;
    private int decisionDifferences;
    private final StringBuilder csv =
        new StringBuilder("t,poseDeltaMeters,velocityDelta,sourceX,sourceY,replayX,replayY\n");

    void accept(
        LogTable original,
        Drive drive,
        ChassisVelocities output,
        double now,
        Optional<String> result) {
      if (result.isPresent() && !result.get().equals(original.get("RealOutputs/Auto/Result", ""))) {
        decisionDifferences++;
      }

      // 决策差异与数值差异分别统计，不能用浮点容差掩盖生命周期变化。
      var expected = original.get("RealOutputs/Localization/FusedPose", Pose2d.ZERO);
      var expectedVelocity =
          original.get("RealOutputs/Drive/ExecutableVelocity", new ChassisVelocities());
      double delta = expected.getTranslation().getDistance(drive.getPose().getTranslation());
      double vd =
          Math.max(
              Math.hypot(expectedVelocity.vx - output.vx, expectedVelocity.vy - output.vy),
              Math.abs(expectedVelocity.omega - output.omega));
      maxPoseDelta = Math.max(maxPoseDelta, delta);
      maxVelocityDelta = Math.max(maxVelocityDelta, vd);

      csv.append(
          String.format(
              Locale.ROOT,
              "%.9f,%.12g,%.12g,%.9f,%.9f,%.9f,%.9f%n",
              now,
              delta,
              vd,
              expected.getX(),
              expected.getY(),
              drive.getPose().getX(),
              drive.getPose().getY()));
      Logger.recordOutput("ReplayCheck/PoseDeltaMeters", delta);
      Logger.recordOutput("ReplayCheck/VelocityDelta", vd);
    }

    Map<String, Object> summary(RobotProfile p, int cycles, double scale) {
      return Map.of(
          "profile",
          p.id(),
          "profileSHA256",
          p.checksum(),
          "cycles",
          cycles,
          "visionScale",
          scale,
          "maxPoseDeltaMeters",
          maxPoseDelta,
          "maxVelocityDelta",
          maxVelocityDelta,
          "autoDecisionDifferences",
          decisionDifferences);
    }

    void validate(double scale, Map<String, Object> summary) {
      if (scale == 1
          && (maxPoseDelta > 1e-9 || maxVelocityDelta > 1e-9 || decisionDifferences > 0)) {
        throw new IllegalStateException("Replay differs: " + summary);
      }
      if (scale != 1 && maxPoseDelta < 1e-7) {
        throw new IllegalStateException("Fusion parameter had no effect");
      }
    }
  }
}
