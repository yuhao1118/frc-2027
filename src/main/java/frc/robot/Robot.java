// 配置日志与命令调度，并明确安排每个机器人周期的执行顺序。
// 输入与定位先于调度，灯效随后输出；设备装配交给 RobotContainer。
package frc.robot;

import com.google.gson.Gson;
import frc.robot.config.Startup;
import frc.robot.generated.SwerveSimulationConstants;
import java.util.ArrayList;
import java.util.List;
import java.util.Map;
import org.littletonrobotics.junction.LogDataReceiver;
import org.littletonrobotics.junction.LogFileUtil;
import org.littletonrobotics.junction.LoggedRobot;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.littletonrobotics.junction.wpilog.WPILOGReader;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.command2.Subsystem;

public class Robot extends LoggedRobot {
  private final RobotContainer container;
  private Command autonomous;
  private final List<String> schedulerEvents = new ArrayList<>();

  public Robot() {
    this(null);
  }

  public Robot(LogDataReceiver verificationReceiver) {
    super(Constants.LOOP_PERIOD_SECONDS);
    var startup = Startup.load();
    recordMetadata(startup);
    configureLogging(startup);
    if (verificationReceiver != null) {
      Logger.addDataReceiver(verificationReceiver);
    }
    Logger.start();

    // 日志先启动，再注册调度事件和装配模块，保证首周期可追踪。
    configureScheduler();
    container = new RobotContainer(startup.identity());
  }

  private void recordMetadata(Startup startup) {
    Logger.recordMetadata("ProjectName", "FRC-2027-SystemCore-Swerve");
    startup.recordMetadata();
    Logger.recordMetadata("WPILib", "2027.0.0-alpha-8");
    Logger.recordMetadata(
        "CoordinateFrame",
        "WPILib blue field, X forward, Y left, CCW radians; fixed across alliances");
    Logger.recordMetadata(
        "HardwareConfigured", Boolean.toString(startup.identity().permitsHardware()));
    Logger.recordMetadata("Drivetrain", "CTRE corvus 26.70.0 / Phoenix Swerve");
    Logger.recordMetadata("SwerveInputSHA256", SwerveSimulationConstants.INPUT_SHA256);
    Logger.recordMetadata(
        "ReplayBoundary", "Raw odometry batches and vision frames; localization recomputed");
  }

  private void configureLogging(Startup startup) {
    switch (Constants.MODE) {
      case REAL -> {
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
        String path = startup.replayPath();
        Logger.setReplaySource(new WPILOGReader(path));
        Logger.addDataReceiver(
            new WPILOGWriter(
                LogFileUtil.addPathSuffix(path, "_replayed"),
                WPILOGWriter.AdvantageScopeOpenBehavior.NEVER));
      }
    }
  }

  private void configureScheduler() {
    var scheduler = CommandScheduler.getInstance();
    scheduler.setPeriod(Constants.LOOP_PERIOD_SECONDS);
    scheduler.onCommandInitialize(command -> recordCommand(command, "INITIALIZE", ""));
    scheduler.onCommandFinish(command -> recordCommand(command, "FINISH", ""));
    scheduler.onCommandInterrupt(
        (command, interruptor) ->
            recordCommand(
                command,
                "INTERRUPT",
                interruptor.map(Command::getName).orElse("cancel/mode-change")));
  }

  private void recordCommand(Command command, String event, String interruptor) {
    // 同一资源快照同时用于单项日志与事件流，避免动态命令名形成日志键。
    var requirements = command.getRequirements().stream().map(Subsystem::getName).sorted().toList();
    Logger.recordOutput("Scheduler/Command", command.getName());
    Logger.recordOutput("Scheduler/Event", event);
    Logger.recordOutput("Scheduler/Requirements", requirements.toArray(String[]::new));
    Logger.recordOutput("Scheduler/Interruptor", interruptor);
    schedulerEvents.add(
        new Gson()
            .toJson(
                Map.of(
                    "command",
                    command.getName(),
                    "event",
                    event,
                    "interruptor",
                    interruptor,
                    "requirements",
                    requirements)));
  }

  @Override
  public void robotPeriodic() {
    container.beforeScheduler();
    CommandScheduler.getInstance().run();
    Logger.recordOutput("Scheduler/Events", schedulerEvents.toArray(String[]::new));
    schedulerEvents.clear();
    container.afterScheduler();
  }

  @Override
  public void disabledInit() {
    CommandScheduler.getInstance().cancelAll();
    container.modeChanged();
  }

  @Override
  public void autonomousInit() {
    CommandScheduler.getInstance().cancelAll();
    container.modeChanged();
    autonomous = container.getAutonomousCommand();
    CommandScheduler.getInstance().schedule(autonomous);
  }

  @Override
  public void autonomousExit() {
    if (autonomous != null) {
      autonomous.cancel();
    }
  }

  @Override
  public void close() {
    if (container != null) {
      container.close();
    }
    super.close();
  }

  @Override
  public void teleopInit() {
    CommandScheduler.getInstance().cancelAll();
    container.modeChanged();
  }

  @Override
  public void utilityInit() {
    CommandScheduler.getInstance().cancelAll();
    container.modeChanged();
  }
}
