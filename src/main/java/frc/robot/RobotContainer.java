// 按运行身份连接底盘、视觉、手柄和灯效，并安装命令绑定。
// 这里只连接模块依赖与周期顺序，设备选择交给各模块装配入口。
package frc.robot;

import frc.robot.Constants.Mode;
import frc.robot.commands.drive.DriveCommands;
import frc.robot.commands.drive.DriveToPose;
import frc.robot.commands.drive.DriveWithHeading;
import frc.robot.commands.drive.FollowTrajectory;
import frc.robot.commands.drive.TeleopDrive;
import frc.robot.commands.lights.WithLights;
import frc.robot.controls.ControlsAssembly;
import frc.robot.controls.DriverControls;
import frc.robot.field.FieldConstants;
import frc.robot.field.FieldTransforms;
import frc.robot.pathplanning.TrajectoryRepository;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.DriveAssembly;
import frc.robot.subsystems.drive.DriveConfig;
import frc.robot.subsystems.lights.LightColor;
import frc.robot.subsystems.lights.LightEffect;
import frc.robot.subsystems.lights.Lights;
import frc.robot.subsystems.lights.LightsAssembly;
import frc.robot.subsystems.lights.LightsConfig;
import frc.robot.subsystems.lights.LightsIOSim;
import frc.robot.subsystems.vision.Vision;
import frc.robot.subsystems.vision.VisionAssembly;
import frc.robot.subsystems.vision.VisionConfig;
import frc.robot.subsystems.vision.VisionField;
import frc.robot.subsystems.vision.VisionIO;
import java.io.IOException;
import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import java.util.Set;
import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.command2.button.Trigger;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.event.EventLoop;
import org.wpilib.fields.Field;
import org.wpilib.system.Filesystem;
import org.wpilib.system.Timer;
import org.wpilib.util.Alert;

/** 纯组合根：调用装配入口、连接观测数据流、安装命令绑定；不做具体控制逻辑。 */
public final class RobotContainer implements AutoCloseable {
  private final Drive drive;
  private final Vision vision;
  private final DriverControls controls;
  private final EventLoop buttons = new EventLoop();
  private final TrajectoryRepository trajectories = new TrajectoryRepository();
  private final Lights lights;
  private final List<Lights.Handle> persistentLights = new ArrayList<>();
  private final Alert hardwareAlert =
      new Alert(
          "Configuration",
          "Hardware not commissioned",
          "Commission the selected robot config after measuring hardware and calibration.",
          Alert.Level.HIGH);

  // 实车装配：按模式调用各模块装配入口，连接依赖与周期顺序；时间取系统时钟。
  public RobotContainer(
      Mode mode, DriveConfig driveConfig, VisionConfig visionConfig, LightsConfig lightsConfig) {
    var driveBuilt = DriveAssembly.create(mode, driveConfig, now());
    this.drive = driveBuilt.drive();
    var field = loadField(mode);
    this.vision =
        VisionAssembly.create(mode, visionConfig, field, driveBuilt.io(), drive, now()).vision();
    this.lights = LightsAssembly.create(mode, lightsConfig, now()).lights();
    this.controls = ControlsAssembly.create(mode);
    trajectories.preload(ROUTES.stream().map(Route::name).toList());
    hardwareAlert.set(Constants.isRealCombat(mode) && !driveConfig.commissioned());
    configurePersistentLights();
    configureBindings(controls);
  }

  /** 显式依赖让仿真与调度器测试能驱动真实生产绑定。 */
  public RobotContainer(
      Drive drive, DriverControls controls, VisionIO visionIO, Optional<VisionField> field) {
    this.drive = drive;
    this.controls = controls;
    this.vision = new Vision(visionIO, field, drive::queueVisionObservation, now());
    var lightsConfig = LightsConfig.combatA();
    this.lights = new Lights(new LightsIOSim(lightsConfig), lightsConfig, now());
    trajectories.preload(ROUTES.stream().map(Route::name).toList());
    configurePersistentLights();
    configureBindings(controls);
  }

  // 场地布局缺失只影响视觉，不阻止底盘运行；回放不读场地文件。
  private static Optional<Field> loadField(Mode mode) {
    if (mode == Mode.REPLAY) {
      return Optional.empty();
    }
    try {
      return Optional.of(
          Field.loadFromFile(
              Filesystem.getDeployDirectory()
                  .toPath()
                  .resolve(FieldConstants.PRACTICE_FIELD_LAYOUT)));
    } catch (IOException e) {
      Logger.recordOutput("Vision/ConfigurationError", e.toString());
      return Optional.empty();
    }
  }

  public Drive drive() {
    return drive;
  }

  public Vision vision() {
    return vision;
  }

  public Lights lights() {
    return lights;
  }

  public DriverControls controls() {
    return controls;
  }

  /** 命令需要的时间由容器传入；取系统时钟，不单独记录回放（对齐 AdvantageKit6766）。 */
  public DoubleSupplier now() {
    return Timer::getTimestamp;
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
                    FieldConstants.ALIGN_PRACTICE_POSE,
                    controls.redAlliance(),
                    FieldConstants.FIELD_LENGTH_METERS),
            DriveToPose.Options.held(),
            now(),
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

  /** 供 OpMode 与测试按名取自动命令；Hold 锁轮，其余为轨迹跟随。 */
  public Command autoCommand(String name) {
    if (name.equals("Hold")) {
      return DriveCommands.lockWheels(drive).withName("AutonomousHold");
    }
    for (var route : ROUTES) {
      if (route.name().equals(name) && trajectories.load(route.name()).isPresent()) {
        return new FollowTrajectory(
            drive,
            route.name(),
            () -> trajectories.load(route.name()),
            this::alliance,
            true,
            now());
      }
    }
    return drive.runOnce(drive::stop).withName("UnknownAuto");
  }

  /** 选中路线时在 disabled 周期预览轨迹位姿与名称，供 AdvantageScope 提前查看。 */
  public void previewTrajectory(String name) {
    var trajectory = trajectories.load(name).orElse(null);
    if (trajectory == null) {
      return;
    }
    Logger.recordOutput("Auto/Trajectory", trajectory.getPoses());
    Logger.recordOutput("Auto/Name", name);
  }

  /** 联盟在自动开始时读取；REAL 未知联盟时 FollowTrajectory 自行拒绝。 */
  public Optional<Boolean> alliance() {
    var match = MatchState.getAlliance();
    if (match.isPresent()) {
      return Optional.of(match.get() == Alliance.RED);
    }
    if (Constants.MODE == Mode.SIM) {
      return Optional.of(System.getProperty("frc.sim.alliance", "blue").equals("red"));
    }
    return Optional.empty();
  }

  private record Route(String name) {}

  private static final List<Route> ROUTES =
      List.of(
          new Route("straight"),
          new Route("arc"),
          new Route("figure8"),
          new Route("rotateTranslate"),
          new Route("return"),
          new Route("continuous"));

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
