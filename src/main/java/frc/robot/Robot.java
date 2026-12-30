// 配置日志与命令调度，启动时解析运行模式，并安排每个周期的执行顺序。
// 输入与定位先于调度，灯效随后输出；OpMode 由原生注解自动注册。
package frc.robot;

import com.google.gson.Gson;
import frc.robot.Constants.Mode;
import frc.robot.field.FieldAssembly;
import frc.robot.subsystems.drive.DriveConfig;
import frc.robot.subsystems.elevator.ElevatorConfig;
import frc.robot.subsystems.lights.LightsConfig;
import frc.robot.subsystems.vision.VisionConfig;
import java.util.ArrayList;
import java.util.HashSet;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Set;
import org.littletonrobotics.junction.LogFileUtil;
import org.littletonrobotics.junction.LoggedOpModeRobot;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.littletonrobotics.junction.wpilog.WPILOGReader;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.SchedulerEvent;

public class Robot extends LoggedOpModeRobot {
  private final Gson gson = new Gson();
  private final RobotContainer container;
  private final List<String> schedulerEvents = new ArrayList<>();

  // 已经记录过中断事件的命令：抢占会先后发出 Interrupted 和 Canceled，一次中断只记一条。
  private final Set<Command> interruptedCommands = new HashSet<>();

  public Robot() {
    super(Constants.LOOP_PERIOD_SECONDS);
    var configs = configsFor(Constants.MODE);
    recordMetadata(configs);
    configureLogging();
    Logger.start();

    // 日志先启动，再注册调度事件和构造模块，保证首周期可追踪。
    configureScheduler();
    var field = FieldAssembly.start(Constants.MODE);
    container =
        RobotContainer.create(
            Constants.MODE, configs.drive, configs.vision, configs.lights, configs.elevator, field);
  }

  private record Configs(
      DriveConfig drive, VisionConfig vision, LightsConfig lights, ElevatorConfig elevator) {}

  // 实车按代号选配置。SIM 和 REPLAY 共用 CombatA 的双电压基线。
  private static Configs configsFor(Mode mode) {
    if (mode == Mode.COMBAT_B) {
      return new Configs(
          DriveConfig.combatB(),
          VisionConfig.combatB(),
          LightsConfig.combatB(),
          ElevatorConfig.combatB());
    }

    return new Configs(
        DriveConfig.combatA(),
        VisionConfig.combatA(),
        LightsConfig.combatA(),
        ElevatorConfig.combatA());
  }

  private void recordMetadata(Configs configs) {
    Logger.recordMetadata("ProjectName", "FRC-2027-SystemCore-Swerve");
    Logger.recordMetadata("RobotMode", Constants.MODE.name());
    Logger.recordMetadata("DriveCalibrationVersion", configs.drive.calibrationVersion());
    Logger.recordMetadata("DriveControl", "drive=Voltage, steer=Voltage");
    Logger.recordMetadata("WPILib", "2027.1-1.0-beta");
    Logger.recordMetadata(
        "CoordinateFrame", "WPILib field center, +X toward blue, +Y left facing blue, CCW radians");
    Logger.recordMetadata("Drivetrain", "CTRE corvus 27.0.0 / Phoenix Swerve");
    Logger.recordMetadata(
        "ReplayBoundary", "Raw odometry batches and vision frames; localization recomputed");
  }

  // 标准 AdvantageKit 日志与回放：实车写盘+NT，仿真写盘+NT，回放读源日志再写 _replayed。
  private void configureLogging() {
    switch (Constants.MODE) {
      case COMBAT_A, COMBAT_B -> {
        Logger.addDataReceiver(new WPILOGWriter("/home/systemcore/logs").withNoCompression());
        Logger.addDataReceiver(new NT4Publisher());
      }
      case SIM -> {
        Logger.addDataReceiver(
            new WPILOGWriter(System.getProperty("frc.log", "logs"))
                .withNoCompression()
                .withAdvantageScopeOpenBehavior(WPILOGWriter.AdvantageScopeOpenBehavior.NEVER));
        Logger.addDataReceiver(new NT4Publisher());
      }
      case REPLAY -> {
        setUseTiming(false);
        String path = LogFileUtil.findReplayLog();
        Logger.setReplaySource(new WPILOGReader(path));
        Logger.addDataReceiver(
            new WPILOGWriter(LogFileUtil.addPathSuffix(path, "_replayed"))
                .withNoCompression()
                .withAdvantageScopeOpenBehavior(WPILOGWriter.AdvantageScopeOpenBehavior.NEVER));
      }
    }
  }

  private void configureScheduler() {
    Scheduler.getDefault().addEventListener(this::recordEvent);
  }

  // v3 调度事件映射到原有日志键：Scheduled 记 INITIALIZE，Completed 记 FINISH，
  // Interrupted、Canceled 与出错记 INTERRUPT；Mounted、Yielded 每周期都有，不记录。
  private void recordEvent(SchedulerEvent event) {
    switch (event) {
      case SchedulerEvent.Scheduled scheduled ->
          recordCommand(scheduled.command(), "INITIALIZE", "");
      case SchedulerEvent.Completed completed -> recordCommand(completed.command(), "FINISH", "");
      case SchedulerEvent.Interrupted interrupted -> {
        Command command = interrupted.command();
        interruptedCommands.add(command);
        recordCommand(command, "INTERRUPT", interrupted.interrupter().name());
      }
      case SchedulerEvent.Canceled canceled -> {
        Command command = canceled.command();

        // 已记录过 Interrupted 的取消不重复记录。
        if (!interruptedCommands.remove(command)) {
          recordCommand(command, "INTERRUPT", "cancel/mode-change");
        }
      }
      case SchedulerEvent.ForkFailure failed -> {
        interruptedCommands.add(failed.command());
        recordCommand(failed.command(), "INTERRUPT", "fork-failure");
      }
      case SchedulerEvent.CompletedWithError errored ->
          recordCommand(errored.command(), "INTERRUPT", "error");
      case SchedulerEvent.Mounted mounted -> {}
      case SchedulerEvent.Yielded yielded -> {}
    }
  }

  private void recordCommand(Command command, String event, String interruptor) {
    // 同一资源快照同时用于单项日志与事件流，避免动态命令名形成日志键。
    var requirements = command.requirements().stream().map(Mechanism::getName).sorted().toList();
    Logger.recordOutput("Scheduler/Command", command.name());
    Logger.recordOutput("Scheduler/Event", event);
    Logger.recordOutput("Scheduler/Requirements", requirements.toArray(String[]::new));
    Logger.recordOutput("Scheduler/Interruptor", interruptor);
    // 固定字段顺序，同一事件在两个回放进程中也有相同的 JSON 文本。
    var entry = new LinkedHashMap<String, Object>();
    entry.put("command", command.name());
    entry.put("event", event);
    entry.put("interruptor", interruptor);
    entry.put("requirements", requirements);
    schedulerEvents.add(gson.toJson(entry));
  }

  /** 供原生注解 OpMode 注入 Robot 后访问模块能力。 */
  public RobotContainer container() {
    return container;
  }

  @Override
  public void robotPeriodic() {
    container.beforeScheduler();
    Scheduler.getDefault().run();
    Logger.recordOutput("Scheduler/Events", schedulerEvents.toArray(String[]::new));
    schedulerEvents.clear();
    container.afterScheduler();
  }

  @Override
  public void disabledStart() {
    container.modeChanged();
  }

  @Override
  public void close() {
    if (container != null) {
      container.close();
    }

    super.close();
  }
}
