// 配置日志与命令调度，启动时解析运行模式，并安排每个周期的执行顺序。
// 输入与定位先于调度，灯效随后输出；OpMode 由原生注解自动注册。
package frc.robot;

import com.google.gson.Gson;
import frc.robot.Constants.Mode;
import frc.robot.commands.drive.PathfindToPose;
import frc.robot.field.FieldAssembly;
import frc.robot.opmode.auto.PracticeRoutes;
import frc.robot.opmode.utility.CourseTuning;
import frc.robot.opmode.utility.ResponseOpModes;
import frc.robot.subsystems.drive.DriveConfig;
import frc.robot.subsystems.elevator.ElevatorConfig;
import frc.robot.subsystems.lights.LightsConfig;
import frc.robot.subsystems.vision.VisionConfig;
import java.util.ArrayList;
import java.util.HashSet;
import java.util.List;
import java.util.Map;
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
import org.wpilib.hardware.hal.RobotMode;

public class Robot extends LoggedOpModeRobot {
  private final RobotContainer container;
  private final FieldAssembly field;
  private final List<String> schedulerEvents = new ArrayList<>();
  // 已经记录过中断事件的命令：抢占会先后发出 Interrupted 和 Canceled，一次中断只记一条。
  private final Set<Command> interruptedCommands = new HashSet<>();

  // 父构造器在扫描返回后立即向 DS 发布。此处只能读取启动参数，不能访问尚未装配的容器。
  @Override
  public void addAnnotatedOpModeClasses(Package pkg) {
    super.addAnnotatedOpModeClasses(pkg);
    // 回放在这里还没有源日志。等开局输入恢复后，按同一组条件裁剪。
    if (Constants.MODE == Mode.REPLAY) return;
    boolean fullPractice =
        FieldAssembly.PRACTICE.equals(FieldAssembly.selectedLayout(Constants.MODE))
            && !FieldAssembly.selectedShortCourse(Constants.MODE);
    filterPracticeModes(fullPractice, CourseTuning.supported(Constants.MODE));
  }

  private void filterPracticeModes(boolean fullPractice, boolean tuningSupported) {
    if (!fullPractice) removeOpMode(RobotMode.AUTONOMOUS, PracticeRoutes.THREE_POST);
    if (!fullPractice || !tuningSupported) {
      for (var name : CourseTuning.UTILITIES) removeOpMode(RobotMode.UTILITY, name);
    }
  }

  // 同版实车包不含桌面入口。源驾驶站给出无效 ID 时，回放也必须拒绝它。
  private void restoreMenu() {
    var source = container.courseTuning();
    filterPracticeModes(field.fullPractice(), source.supported());
    if (!source.simulated()) {
      removeOpMode(RobotMode.AUTONOMOUS, PathfindToPose.AUTO_NAME);
      removeOpMode(RobotMode.AUTONOMOUS, PracticeRoutes.THREE_POST);
      removeOpMode(RobotMode.UTILITY, ResponseOpModes.STEER);
      removeOpMode(RobotMode.UTILITY, ResponseOpModes.FORWARD);
      removeOpMode(RobotMode.UTILITY, ResponseOpModes.REVERSE);
    }
    publishOpModes();
  }

  public Robot() {
    super(Constants.LOOP_PERIOD_SECONDS);
    var configs = configsFor(Constants.MODE);
    recordMetadata(configs);
    configureLogging();
    Logger.start();

    // 日志先启动，再注册调度事件和构造模块，保证首周期可追踪。
    configureScheduler();
    field = FieldAssembly.start(Constants.MODE);
    try {
      container =
          RobotContainer.create(
              Constants.MODE,
              configs.drive,
              configs.vision,
              configs.lights,
              configs.elevator,
              field);
      if (Constants.MODE == Mode.REPLAY) restoreMenu();
    } catch (RuntimeException | Error failure) {
      field.close();
      throw failure;
    }
  }

  private record Configs(
      DriveConfig drive, VisionConfig vision, LightsConfig lights, ElevatorConfig elevator) {}

  // 实车按代号取配置；仿真与回放都用 CombatA 配置开发（对齐 AdvantageKit6766 单配置）。
  // 显式 A/B 分支，不在配置工厂选择处用三目，保证可读性。
  private static Configs configsFor(Mode mode) {
    DriveConfig drive;
    VisionConfig vision;
    LightsConfig lights;
    ElevatorConfig elevator;
    if (mode == Mode.COMBAT_B) {
      drive = DriveConfig.combatB();
      vision = VisionConfig.combatB();
      lights = LightsConfig.combatB();
      elevator = ElevatorConfig.combatB();
    } else {
      if (mode == Mode.SIM) drive = DriveConfig.simulation();
      else drive = DriveConfig.combatA();
      vision = VisionConfig.combatA();
      lights = LightsConfig.combatA();
      elevator = ElevatorConfig.combatA();
    }
    return new Configs(drive, vision, lights, elevator);
  }

  private void recordMetadata(Configs configs) {
    Logger.recordMetadata("ProjectName", "FRC-2027-SystemCore-Swerve");
    Logger.recordMetadata("RobotMode", Constants.MODE.name());
    Logger.recordMetadata("CourseTuningSchema", "1");
    Logger.recordMetadata("DriveCalibrationVersion", configs.drive.calibrationVersion());
    Logger.recordMetadata("DriveControl", configs.drive.control().toString());
    Logger.recordMetadata("WPILib", "2027.0.0-alpha-8");
    Logger.recordMetadata(
        "CoordinateFrame",
        "WPILib blue field, X forward, Y left, CCW radians; fixed across alliances");
    Logger.recordMetadata("Drivetrain", "CTRE corvus 26.70.0 / Phoenix Swerve");
    Logger.recordMetadata(
        "ReplayBoundary", "Raw odometry batches and vision frames; localization recomputed");
  }

  // 标准 AdvantageKit 日志与回放：实车写盘+NT，仿真写盘+NT，回放读源日志再写 _replayed。
  private void configureLogging() {
    switch (Constants.MODE) {
      case COMBAT_A, COMBAT_B -> {
        Logger.addDataReceiver(new WPILOGWriter("/home/systemcore/logs"));
        Logger.addDataReceiver(new NT4Publisher());
      }
      case SIM -> {
        Logger.addDataReceiver(
            new WPILOGWriter(
                System.getProperty("frc.log", "logs"),
                WPILOGWriter.AdvantageScopeOpenBehavior.NEVER));
        Logger.addDataReceiver(new NT4Publisher());
      }
      case REPLAY -> {
        setUseTiming(false);
        String path = LogFileUtil.findReplayLog();
        Logger.setReplaySource(new WPILOGReader(path));
        Logger.addDataReceiver(
            new WPILOGWriter(
                LogFileUtil.addPathSuffix(path, "_replayed"),
                WPILOGWriter.AdvantageScopeOpenBehavior.NEVER));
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
    schedulerEvents.add(
        new Gson()
            .toJson(
                Map.of(
                    "command",
                    command.name(),
                    "event",
                    event,
                    "interruptor",
                    interruptor,
                    "requirements",
                    requirements)));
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
  public void disabledInit() {
    container.modeChanged();
  }

  @Override
  public void close() {
    if (container != null) {
      container.close();
    }
    if (field != null) field.close();
    super.close();
  }
}
