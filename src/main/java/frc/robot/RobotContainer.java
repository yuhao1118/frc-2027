// 按运行身份连接底盘、视觉、手柄和灯效，并安装命令绑定。
// 这里只连接模块依赖与周期顺序，设备选择统一交给 IOFactory。
package frc.robot;

import frc.robot.commands.auto.AutoSequence;
import frc.robot.commands.auto.TrajectoryRepository;
import frc.robot.commands.drive.CharacterizeDrive;
import frc.robot.commands.drive.CharacterizeDrive.Options.*;
import frc.robot.commands.drive.DriveCommands;
import frc.robot.commands.drive.DriveToPose;
import frc.robot.commands.drive.DriveWithHeading;
import frc.robot.commands.drive.TeleopDrive;
import frc.robot.commands.drive.WheelRadiusCalibration;
import frc.robot.commands.lights.WithLights;
import frc.robot.config.*;
import frc.robot.config.robots.Profiles;
import frc.robot.controls.DriverControls;
import frc.robot.controls.DriverIO;
import frc.robot.controls.DriverIOGamepad;
import frc.robot.field.FieldTransforms;
import frc.robot.opmode.CommandOpMode;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.DriveIO;
import frc.robot.subsystems.lights.*;
import frc.robot.subsystems.vision.Vision;
import frc.robot.subsystems.vision.VisionField;
import frc.robot.subsystems.vision.VisionIO;
import java.io.IOException;
import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import java.util.Set;
import java.util.function.Supplier;
import org.littletonrobotics.junction.LoggedOpModeRobot;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.command2.button.Trigger;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.event.EventLoop;
import org.wpilib.fields.Field;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.system.Filesystem;
import org.wpilib.util.Alert;

/** 纯组合根：选择 IO、连接观测数据流、安装命令绑定；不做具体控制逻辑。 */
public final class RobotContainer implements AutoCloseable {
  private final Drive drive;
  private final Vision vision;
  private final DriverControls controls;
  private final LoopClock clock;
  private final EventLoop buttons = new EventLoop();
  private final TrajectoryRepository trajectories = new TrajectoryRepository();
  private final Lights lights;
  private final List<Lights.Handle> persistentLights = new ArrayList<>();
  private final Alert hardwareAlert =
      new Alert(
          "Configuration",
          "Hardware not commissioned",
          "Commission the selected robot profile after measuring hardware and calibration.",
          Alert.Level.HIGH);

  public RobotContainer(RuntimeIdentity identity) {
    this(identity, new LoopClock());
  }

  private RobotContainer(RuntimeIdentity identity, LoopClock clock) {
    this(assemble(identity, clock), new DriverControls(driverIO(identity.mode())), clock);
    hardwareAlert.set(
        !identity.error().isEmpty()
            || identity.mode() == Constants.Mode.REAL && !identity.permitsHardware());
  }

  private record Assembly(
      Drive drive, VisionIO vision, Optional<VisionField> field, LightsIO lights) {}

  private static DriverIO driverIO(Constants.Mode mode) {
    if (mode == Constants.Mode.REPLAY) {
      return new DriverIO() {};
    }
    return new DriverIOGamepad(0);
  }

  private static Assembly assemble(RuntimeIdentity identity, LoopClock clock) {
    var profile = identity.profile().orElseGet(Profiles::primary);
    DriveIO io = IOFactory.drive(identity, clock::now);
    var drive = new Drive(io, profile, clock::now, clock::disabled);
    Optional<Field> field = Optional.empty();
    if (identity.profile().isPresent()) {
      try {
        field =
            Optional.of(
                Field.loadFromFile(
                    Filesystem.getDeployDirectory().toPath().resolve(profile.fieldLayout())));
      } catch (IOException e) {
        // 场地布局缺失只影响视觉，不阻止底盘运行。
        Logger.recordOutput("Vision/ConfigurationError", e.toString());
      }
    }
    return new Assembly(
        drive,
        IOFactory.vision(identity, field, io, drive, clock::now),
        field.map(VisionField::fromField),
        IOFactory.lights(identity));
  }

  private RobotContainer(Assembly assembly, DriverControls controls, LoopClock clock) {
    this(assembly.drive(), controls, assembly.vision(), assembly.field(), clock, assembly.lights());
  }

  /** 显式依赖让仿真与调度器测试能驱动真实生产绑定。 */
  public RobotContainer(
      Drive drive, DriverControls controls, VisionIO visionIO, Optional<VisionField> field) {
    this(
        drive,
        controls,
        visionIO,
        field,
        new LoopClock(),
        new LightsIOSim(drive.profile().lights()));
  }

  private RobotContainer(
      Drive drive,
      DriverControls controls,
      VisionIO visionIO,
      Optional<VisionField> field,
      LoopClock clock,
      LightsIO lightsIO) {
    this.drive = drive;
    this.controls = controls;
    this.clock = clock;
    vision = new Vision(visionIO, field, drive::queueVisionObservation, clock::now);
    trajectories.preload(ROUTES.stream().map(Route::name).toList());
    lights = new Lights(lightsIO, drive.profile().lights(), clock::now);
    configurePersistentLights();
    configureBindings(controls);
  }

  private void configurePersistentLights() {
    // 基础联盟色先提交，健康任务再按优先级覆盖相同分区。
    persistentLights.add(
        lights.submit(
            new Lights.Task(
                "base-alliance",
                Set.of(),
                Lights.BASE,
                Lights.TaskKind.STATIC,
                this::allianceEffect,
                () -> 0,
                .1,
                true)));

    persistentLights.add(
        lights.submit(
            new Lights.Task(
                "health-fault",
                Set.of(),
                Lights.FAULT,
                Lights.TaskKind.STATE,
                this::faultEffect,
                () -> 0,
                .1,
                true)));

    persistentLights.add(
        lights.submit(
            new Lights.Task(
                "health-warning",
                Set.of(),
                Lights.WARNING,
                Lights.TaskKind.STATE,
                this::warningEffect,
                () -> 0,
                .1,
                true)));
  }

  private LightEffect allianceEffect() {
    var color = alliance().map(RobotContainer::allianceColor).orElse(LightColor.WHITE);
    return LightEffect.solid(color);
  }

  private static LightColor allianceColor(boolean red) {
    if (red) {
      return LightColor.RED;
    }
    return LightColor.BLUE;
  }

  private LightEffect faultEffect() {
    if (!drive.localization().healthy()) {
      return LightEffect.blink(LightColor.FAULT, .3);
    }
    return null;
  }

  private LightEffect warningEffect() {
    if (drive.localization().healthy() && !drive.localization().precise()) {
      return LightEffect.blink(LightColor.WARNING, 1);
    }
    return null;
  }

  private void configureBindings(DriverControls controls) {
    var scheduler = CommandScheduler.getInstance();
    scheduler.setActiveButtonLoop(buttons);
    // 默认驾驶与按钮共用已记录输入，锁轮优先于对位和朝向辅助。
    drive.setDefaultCommand(new TeleopDrive(drive, controls::driveRequest));
    var teleopConnected =
        new Trigger(buttons, () -> RobotState.isTeleopEnabled() && controls.connected());
    teleopConnected.and(controls::xLock).whileTrue(DriveCommands.lockWheels(drive));

    teleopConnected
        .and(() -> controls.holdHeading() && !controls.xLock() && !controls.alignPose())
        .whileTrue(
            new WithLights(
                new DriveWithHeading(drive, controls::driveRequest, drive::getRotation, true),
                lights,
                Lights.Task.state(
                    "assist-heading", Lights.ACTION, () -> LightEffect.chase(LightColor.AIM))));
    teleopConnected
        .and(() -> controls.alignPose() && !controls.xLock())
        .whileTrue(alignmentCommand());

    // whileTrue 只在上升沿重调度，重置方向不能中断仍按住的辅助。
    teleopConnected
        .and(
            () ->
                controls.resetForward()
                    && !controls.xLock()
                    && !controls.alignPose()
                    && !controls.holdHeading())
        .onTrue(DriveCommands.resetForward(drive, controls));
  }

  private Command alignmentCommand() {
    var command =
        new DriveToPose(
            drive,
            () ->
                FieldTransforms.mirror(
                    new Pose2d(3, 3, Rotation2d.ZERO), controls.redAlliance(), 16),
            DriveToPose.Options.held(),
            clock::now,
            controls::manualOverride);
    return new WithLights(
        command,
        lights,
        Lights.Task.state("assist-pose", Lights.ACTION, () -> alignmentEffect(command)));
  }

  private static LightEffect alignmentEffect(DriveToPose command) {
    if (command.atGoal()) {
      return LightEffect.solid(LightColor.READY);
    }
    return LightEffect.chase(LightColor.AIM);
  }

  /** 固定顺序独立于 v2 Subsystem 遍历，保证输入先于调度。 */
  public void beforeScheduler() {
    clock.update();
    controls.update();
    drive.readInputs();
    vision.updateInputs();
    lights.readInputs();
    drive.updateLocalization();
  }

  public void afterScheduler() {
    for (var handle : persistentLights) {
      handle.renew();
    }
    lights.render();
  }

  public void modeChanged() {
    lights.modeChanged();
  }

  /** 供 OpMode 注册：Teleop + 活动项 + 预载成功的轨迹项 + 标定工具。 */
  public void registerOpModes(LoggedOpModeRobot robot) {
    for (var option : buildOpModeOptions()) {
      robot.addOpMode(option.mode(), option.name(), () -> new CommandOpMode(option.command()));
    }
  }

  /** 供测试按名取命令；生产由 OpMode 调度。 */
  public Command autoCommand(String name) {
    for (var option : buildOpModeOptions()) {
      if (option.name().equals(name)) {
        return option.command().get();
      }
    }
    return drive.runOnce(drive::stop).withName("UnknownAuto");
  }

  /** 联盟在自动开始时读取；REAL 未知联盟时 AutoSequence 自行拒绝。 */
  public Optional<Boolean> alliance() {
    var match = MatchState.getAlliance();
    if (match.isPresent()) {
      return Optional.of(match.get() == Alliance.RED);
    }
    if (Constants.MODE == Constants.Mode.SIM) {
      return Optional.of(System.getProperty("frc.sim.alliance", "blue").equals("red"));
    }
    return Optional.empty();
  }

  private List<OpModeOption> buildOpModeOptions() {
    var options = new ArrayList<OpModeOption>();
    options.add(new OpModeOption(RobotMode.TELEOPERATED, "Teleop", () -> null));
    options.add(
        new OpModeOption(
            RobotMode.AUTONOMOUS,
            "Hold",
            () -> DriveCommands.lockWheels(drive).withName("AutonomousHold")));
    for (var route : ROUTES) {
      if (trajectories.load(route.name()).isPresent()) {
        options.add(
            new OpModeOption(
                RobotMode.AUTONOMOUS,
                route.name(),
                () ->
                    new AutoSequence(
                        drive,
                        route.name(),
                        () -> trajectories.load(route.name()),
                        this::alliance,
                        true,
                        clock::now)));
      }
    }
    options.add(
        new OpModeOption(
            RobotMode.UTILITY, "WheelRadius", () -> new WheelRadiusCalibration(drive, clock::now)));
    for (var sysid : SYSID) {
      options.add(
          new OpModeOption(
              RobotMode.UTILITY,
              sysid.name(),
              () -> new CharacterizeDrive(drive, clock::now, sysid.options())));
    }
    return options;
  }

  private record OpModeOption(RobotMode mode, String name, Supplier<Command> command) {}

  private record Route(String name) {}

  private record SysId(String name, CharacterizeDrive.Options options) {}

  private static final List<Route> ROUTES =
      List.of(
          new Route("straight"),
          new Route("arc"),
          new Route("figure8"),
          new Route("rotateTranslate"),
          new Route("return"),
          new Route("continuous"));

  private static final List<SysId> SYSID =
      List.of(
          new SysId(
              "SysIdDriveQuasistaticForward",
              new CharacterizeDrive.Options(Mode.QUASISTATIC, Axis.DRIVE, Direction.FORWARD)),
          new SysId(
              "SysIdDriveQuasistaticReverse",
              new CharacterizeDrive.Options(Mode.QUASISTATIC, Axis.DRIVE, Direction.REVERSE)),
          new SysId(
              "SysIdDriveDynamicForward",
              new CharacterizeDrive.Options(Mode.DYNAMIC, Axis.DRIVE, Direction.FORWARD)),
          new SysId(
              "SysIdDriveDynamicReverse",
              new CharacterizeDrive.Options(Mode.DYNAMIC, Axis.DRIVE, Direction.REVERSE)),
          new SysId(
              "SysIdSteerQuasistaticForward",
              new CharacterizeDrive.Options(Mode.QUASISTATIC, Axis.STEER, Direction.FORWARD)),
          new SysId(
              "SysIdSteerQuasistaticReverse",
              new CharacterizeDrive.Options(Mode.QUASISTATIC, Axis.STEER, Direction.REVERSE)),
          new SysId(
              "SysIdSteerDynamicForward",
              new CharacterizeDrive.Options(Mode.DYNAMIC, Axis.STEER, Direction.FORWARD)),
          new SysId(
              "SysIdSteerDynamicReverse",
              new CharacterizeDrive.Options(Mode.DYNAMIC, Axis.STEER, Direction.REVERSE)));

  @Override
  public void close() {
    var scheduler = CommandScheduler.getInstance();
    var active = scheduler.requiring(drive);
    if (active != null) {
      scheduler.cancel(active);
    }
    scheduler.removeDefaultCommand(drive);
    if (scheduler.getActiveButtonLoop() == buttons) {
      scheduler.setActiveButtonLoop(scheduler.getDefaultButtonLoop());
    }
    buttons.clear();
    vision.close();
    lights.close();
    drive.close();
    hardwareAlert.close();
  }
}
