// 有限运行完整 Robot 回放，重算模式、调度、手柄、视觉和灯效。
// 逐周期比较源日志输出，回放关闭物理及 HAL 仿真扩展。
package frc.robot.telemetry;

import com.google.gson.GsonBuilder;
import frc.robot.Robot;
import java.nio.file.*;
import java.util.*;
import org.littletonrobotics.junction.*;
import org.littletonrobotics.junction.wpilog.WPILOGReader;
import org.wpilib.driverstation.internal.DriverStationBackend;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.kinematics.ChassisVelocities;

/** 完整 Robot 回放，含模式切换、调度器、手柄、视觉与灯效。 */
public final class FiniteRobotReplay {
  private FiniteRobotReplay() {}

  private static final class SteppableRobot extends Robot {
    SteppableRobot(LogDataReceiver receiver) {
      super(receiver);
    }

    void cycle() {
      loopFunc();
    }
  }

  private static final class Capture implements LogDataReceiver {
    final List<LogTable> tables = new ArrayList<>();

    @Override
    public void putTable(LogTable table) {
      tables.add(LogTable.clone(table));
    }
  }

  public static void main(String[] args) throws Exception {
    if (args.length != 1 || System.getenv("AKIT_LOG_PATH") == null) {
      throw new IllegalArgumentException(
          "FiniteRobotReplay requires source argument and AKIT_LOG_PATH");
    }
    if (!HAL.initialize()) {
      throw new IllegalStateException("HAL");
    }
    int cycles = countCycles(args[0]);
    var capture = new Capture();
    replayCycles(capture, cycles);
    var comparison = compare(args[0], capture);
    var summary = comparison.summary();
    var replayPath = Path.of(LogFileUtil.addPathSuffix(args[0], "_replayed"));
    Files.writeString(
        replayPath.resolveSibling("robot-replay-summary.json"),
        new GsonBuilder().setPrettyPrinting().create().toJson(summary) + "\n");
    System.out.println(summary);
    comparison.validate();
  }

  static int countCycles(String path) {
    var source = new WPILOGReader(path);
    source.start();
    var input = new LogTable(0);
    int cycles = 0;
    while (source.updateTable(input)) {
      cycles++;
    }
    return cycles;
  }

  private static void replayCycles(Capture capture, int cycles) {
    try (var robot = new SteppableRobot(capture)) {
      Logger.AdvancedHooks.invokePeriodicAfterUser(0, 0);
      DriverStationBackend.observeUserProgramStarting();
      for (int i = 1; i < cycles; i++) {
        Logger.AdvancedHooks.invokePeriodicBeforeUser();
        robot.cycle();
        Logger.AdvancedHooks.invokePeriodicAfterUser(0, 0);
      }
      // 单独的终止表让 WPILOGReader 返回最后处理的那一周期；
      // 这里再推进回放源会命中 EOF，Logger 会直接退出 JVM。
      Logger.AdvancedHooks.invokePeriodicAfterUser(0, 0);
    } finally {
      Logger.end();
    }
  }

  private static Comparison compare(String path, Capture capture) {
    var original = new WPILOGReader(path);
    original.start();
    var a = new LogTable(0);
    var comparison = new Comparison();
    while (original.updateTable(a)) {
      if (comparison.compared >= capture.tables.size()) {
        throw new IllegalStateException("Replay ended early");
      }
      // vendor reader 不读取 ReplayOutputs，直接比较 receiver 捕获的输出表。
      var b = capture.tables.get(comparison.compared);
      comparison.accept(a, b);
    }
    return comparison;
  }

  private static final class Comparison {
    double poseDelta;
    double velocityDelta;
    int decisions;
    int compared;
    private static final String[] KEYS = {
      "Drive/Request",
      "Auto/Result",
      "Localization/Quality",
      "Localization/Vision/front-left/Decision",
      "Localization/Vision/front-right/Decision",
      "Localization/Vision/rear/Decision",
      "Lights/Regions/left/Source",
      "Lights/Regions/right/Source"
    };

    void accept(LogTable a, LogTable b) {
      compared++;
      var p = a.get("RealOutputs/Localization/FusedPose", Pose2d.ZERO);
      var q = b.get("ReplayOutputs/Localization/FusedPose", Pose2d.ZERO);
      poseDelta =
          Math.max(
              poseDelta,
              Math.max(
                  p.getTranslation().getDistance(q.getTranslation()),
                  Math.abs(p.getRotation().minus(q.getRotation()).getRadians())));
      var v = a.get("RealOutputs/Drive/ExecutableVelocity", new ChassisVelocities());
      var w = b.get("ReplayOutputs/Drive/ExecutableVelocity", new ChassisVelocities());
      velocityDelta =
          Math.max(
              velocityDelta,
              Math.max(Math.hypot(v.vx - w.vx, v.vy - w.vy), Math.abs(v.omega - w.omega)));
      for (String k : KEYS) {
        if (!a.get("RealOutputs/" + k, "").equals(b.get("ReplayOutputs/" + k, ""))) {
          decisions++;
        }
      }
    }

    Map<String, Object> summary() {
      return Map.of(
          "cycles",
          compared,
          "maxPoseDelta",
          poseDelta,
          "maxVelocityDelta",
          velocityDelta,
          "decisionDifferences",
          decisions,
          "scope",
          "Production Robot + replay IO + v2 scheduler + vision decisions + lights arbitration");
    }

    void validate() {
      if (poseDelta > 1e-9 || velocityDelta > 1e-9 || decisions != 0) {
        throw new IllegalStateException("Full Robot replay differs");
      }
    }
  }
}
