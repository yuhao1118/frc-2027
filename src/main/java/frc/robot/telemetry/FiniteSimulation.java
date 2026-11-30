// 有限运行真实 Robot 主循环并生成原生 WPILOG 与性能摘要。
// 自动与手动输入驱动独立物理真值，周期结束后检查停车及日志结果。
package frc.robot.telemetry;

import com.google.gson.GsonBuilder;
import frc.robot.Robot;
import frc.robot.commands.auto.AutoDefinition;
import java.io.IOException;
import java.nio.file.*;
import java.util.*;
import java.util.TreeSet;
import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.wpilog.WPILOGReader;
import org.wpilib.driverstation.Gamepad;
import org.wpilib.driverstation.internal.DriverStationBackend;
import org.wpilib.hardware.hal.*;
import org.wpilib.simulation.*;

/** 运行生产 Robot、DS 切换、v2 调度器、PhotonVision、灯效与原生 logger。 */
public final class FiniteSimulation {
  private FiniteSimulation() {}

  private static final class SteppableRobot extends Robot {
    void cycle() {
      loopFunc();
    }
  }

  public static void main(String[] args) throws Exception {
    var config = RunConfig.parse(args);
    configureRuntime(config);
    configureDriverStation();
    var performance = runCycles(config);
    var audit = auditLog(config.out().resolve("robot.wpilog"));
    audit.validate(config);
    var summary = performance.summary(config, audit);
    Files.writeString(
        config.out().resolve("performance.json"),
        new GsonBuilder().setPrettyPrinting().create().toJson(summary) + "\n");
    System.out.println(summary);
    performance.validate();
  }

  private record RunConfig(String profile, String mode, String path, int cycles, Path out) {
    static RunConfig parse(String[] args) {
      var arguments = new ToolArguments(args);
      String profile = arguments.text(0, "6766-A");
      String mode = arguments.text(1, "auto");
      String path = arguments.text(2, "straight");
      int cycles = arguments.integer(3, 2000);
      String outputDirectory = arguments.text(4, "validation/fullRobot/" + profile + "-" + mode);
      Path out = Path.of(outputDirectory);
      if (cycles < 200 || !Set.of("auto", "manual").contains(mode)) {
        throw new IllegalArgumentException("mode/cycles");
      }
      if (mode.equals("auto") && !AutoDefinition.BY_NAME.containsKey(path)) {
        throw new IllegalArgumentException("Unknown autonomous " + path);
      }
      return new RunConfig(profile, mode, path, cycles, out);
    }

    boolean manual() {
      return mode.equals("manual");
    }
  }

  private static void configureRuntime(RunConfig config) throws IOException {
    Files.createDirectories(config.out());
    System.setProperty("frc.sim.profile", config.profile());
    System.setProperty("frc.auto", config.path());
    String initialPose = "2,2,0";
    if (config.manual()) {
      initialPose = "0,0,0";
    }
    System.setProperty("frc.sim.pose", initialPose);
    System.setProperty("frc.log", config.out().resolve("robot.wpilog").toString());
    if (!HAL.initialize()) {
      throw new IllegalStateException("HAL");
    }
    SimHooks.pauseTiming();
  }

  private static void configureDriverStation() {
    DriverStationSim.resetData();
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setAllianceStationId(AllianceStationID.BLUE_1);
    DriverStationSim.setJoystickIsGamepad(0, true);
    DriverStationSim.setJoystickAxesMaximumIndex(0, 5);
    DriverStationSim.setJoystickAxesAvailable(0, 0x3f);
    DriverStationSim.setJoystickButtonsMaximumIndex(0, 10);
    DriverStationSim.setJoystickButtonsAvailable(0, 0x7ff);
    DriverStationSim.setJoystickName(0, "FiniteSimulation Gamepad");
  }

  private static Performance runCycles(RunConfig config) {
    var performance = new Performance();
    try (var robot = new SteppableRobot()) {
      robot.simulationInit();
      Logger.AdvancedHooks.invokePeriodicAfterUser(0, 0);
      DriverStationBackend.observeUserProgramStarting();
      for (int i = 0; i < config.cycles(); i++) {
        updateDriverStation(config, i);
        long elapsed = runCycle(robot);
        performance.record(i, elapsed, Logger.getReceiverQueueFault());
      }
      // 原生 reader 不返回最后一个周期，另写终止表保留最终禁用输出。
      Logger.AdvancedHooks.invokePeriodicBeforeUser();
      Logger.AdvancedHooks.invokePeriodicAfterUser(0, 0);
    } finally {
      Logger.end();
    }
    return performance;
  }

  private static void updateDriverStation(RunConfig config, int i) {
    DriverStationSim.setEnabled(i >= 20 && i < config.cycles() - 20);
    RobotMode robotMode = RobotMode.AUTONOMOUS;
    if (config.manual()) {
      robotMode = RobotMode.TELEOPERATED;
      updateGamepad(config.cycles(), i);
    }
    DriverStationSim.setRobotMode(robotMode);
    DriverStationSim.notifyNewData();
    SimHooks.stepTiming(.01);
  }

  private static void updateGamepad(int cycles, int i) {
    // 通过真实 DS 解析覆盖慢速、锁轮、航向保持和断连。
    DriverStationSim.setJoystickAxis(0, Gamepad.Axis.LEFT_Y.value, -.35 * Math.sin(i * .006));
    DriverStationSim.setJoystickAxis(0, Gamepad.Axis.LEFT_X.value, -.2 * Math.sin(i * .008));
    DriverStationSim.setJoystickAxis(0, Gamepad.Axis.RIGHT_X.value, -.25 * Math.sin(i * .004));
    DriverStationSim.setJoystickButton(0, Gamepad.Button.RIGHT_BUMPER.value, i % 500 > 300);
    DriverStationSim.setJoystickButton(
        0, Gamepad.Button.LEFT_BUMPER.value, i % 500 > 150 && i % 500 < 200);
    DriverStationSim.setJoystickButton(0, Gamepad.Button.START.value, i % 500 == 250);
    DriverStationSim.setJoystickButton(0, Gamepad.Button.FACE_DOWN.value, i % 500 > 450);
    DriverStationSim.setJoystickButton(0, Gamepad.Button.FACE_UP.value, i % 700 > 550);
    int axesAvailable = 0x3f;
    int buttonsAvailable = 0x7ff;
    if (i > cycles - 100) {
      axesAvailable = 0;
      buttonsAvailable = 0;
    }
    DriverStationSim.setJoystickAxesAvailable(0, axesAvailable);
    DriverStationSim.setJoystickButtonsAvailable(0, buttonsAvailable);
  }

  private static long runCycle(SteppableRobot robot) {
    long start = System.nanoTime();
    Logger.AdvancedHooks.invokePeriodicBeforeUser();
    long beforeUser = System.nanoTime();
    robot.cycle();
    long afterUser = System.nanoTime();
    Logger.AdvancedHooks.invokePeriodicAfterUser(afterUser - beforeUser, beforeUser - start);
    return System.nanoTime() - start;
  }

  private static final class Performance {
    final List<Long> durations = new ArrayList<>();
    int overrun;
    int consecutive;
    int worstConsecutive;
    int queueFaultCycles;

    void record(int i, long elapsed, boolean queueFault) {
      if (queueFault) {
        queueFaultCycles++;
      }
      if (i >= 200) {
        durations.add(elapsed);
        if (elapsed > 10_000_000) {
          overrun++;
          consecutive++;
        } else {
          consecutive = 0;
        }
        worstConsecutive = Math.max(worstConsecutive, consecutive);
      }
    }

    double p99() {
      if (durations.isEmpty()) {
        return 0;
      }
      Collections.sort(durations);
      int index = Math.min(durations.size() - 1, (int) Math.ceil(durations.size() * .99) - 1);
      return durations.get(index) / 1e6;
    }

    Map<String, Object> summary(RunConfig config, MotionAudit audit) {
      return Map.ofEntries(
          Map.entry("profile", config.profile()),
          Map.entry("mode", config.mode()),
          Map.entry("auto", config.path()),
          Map.entry("cycles", config.cycles()),
          Map.entry("warmupCycles", 200),
          Map.entry("measuredCycles", durations.size()),
          Map.entry("p99Millis", p99()),
          Map.entry("overruns10ms", overrun),
          Map.entry("maxConsecutiveOverruns", worstConsecutive),
          Map.entry("queueFaultCycles", queueFaultCycles),
          Map.entry("disabledMotionCycles", audit.disabledMotion()),
          Map.entry("disconnectedEnabledCycles", audit.disconnectedEnabled()),
          Map.entry("requestsObserved", audit.requests()),
          Map.entry("autoResult", audit.finalResult()),
          Map.entry(
              "scope",
              "Production Robot.loopFunc + Logger before/after; desktop accelerated simulated clock."));
    }

    void validate() {
      if (p99() >= 8 || worstConsecutive > 1 || queueFaultCycles > 0) {
        throw new IllegalStateException("Full Robot performance gate");
      }
    }
  }

  private static MotionAudit auditLog(Path path) {
    var reader = new WPILOGReader(path.toString());
    reader.start();
    var table = new LogTable(0);
    String finalResult = "";
    int disabledMotion = 0;
    int disconnectedEnabled = 0;
    var requests = new TreeSet<String>();
    while (reader.updateTable(table)) {
      String request = table.get("RealOutputs/Drive/Request", "");
      if (!request.isEmpty()) {
        requests.add(request);
      }
      if (table.get("Runtime/Clock/Disabled", true)
          && !request.isEmpty()
          && !request.equals("Idle")) {
        disabledMotion++;
      }
      if (!table.get("Runtime/Clock/Disabled", true) && !table.get("Driver/Connected", true)) {
        disconnectedEnabled++;
      }
      finalResult = table.get("RealOutputs/Auto/Result", finalResult);
    }
    return new MotionAudit(finalResult, disabledMotion, disconnectedEnabled, requests);
  }

  private record MotionAudit(
      String finalResult, int disabledMotion, int disconnectedEnabled, Set<String> requests) {
    void validate(RunConfig config) {
      if (disabledMotion > 0
          || config.manual()
              && (disconnectedEnabled == 0
                  || !requests.contains("Velocity")
                  || !requests.contains("Brake"))) {
        throw new IllegalStateException("DS motion/lock/disconnect gate " + requests);
      }
      var definition = AutoDefinition.BY_NAME.get(config.path());
      boolean trajectory =
          definition != null && definition.kind() == AutoDefinition.Kind.TRAJECTORY;
      if (!config.manual() && trajectory && !finalResult.equals("SUCCESS")) {
        throw new IllegalStateException("Full Robot auto result: " + finalResult);
      }
    }
  }
}
