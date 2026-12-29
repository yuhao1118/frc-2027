// 纯组合根：生产入口按运行模式调用各模块的 Assembly，再用唯一的构造器连接依赖、安装绑定与寻路入口。
// 灯效语义效果归 Lights，绑定归 ControlBindings，寻路由各命令调度，上层流程归 Superstructure。
// 全局状态（PoseState、GamePieceState）在此创建，PoseState 先于底盘装配；联盟与时间由容器统一暴露入口。
package frc.robot;

import frc.robot.Constants.Mode;
import frc.robot.controls.ControlBindings;
import frc.robot.controls.ControlsAssembly;
import frc.robot.controls.DriverControls;
import frc.robot.field.FieldAssembly;
import frc.robot.field.FieldGrid;
import frc.robot.field.ReefGeometry;
import frc.robot.lib.hardware.ctre.TalonFXLimitWriter;
import frc.robot.pathplanning.Navigator;
import frc.robot.pathplanning.follower.PoseController;
import frc.robot.pathplanning.input.TrajectoryConfig;
import frc.robot.pathplanning.planner.RoutePlanner;
import frc.robot.robotstate.GamePieceState;
import frc.robot.robotstate.HealthState;
import frc.robot.robotstate.PoseState;
import frc.robot.robotstate.PowerState;
import frc.robot.robotstate.RobotComponentState;
import frc.robot.subsystems.arm.Arm;
import frc.robot.subsystems.arm.ArmAssembly;
import frc.robot.subsystems.arm.ArmConfig;
import frc.robot.subsystems.arm.ArmIOSim;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.DriveAssembly;
import frc.robot.subsystems.drive.DriveConfig;
import frc.robot.subsystems.drive.DriveIOSim;
import frc.robot.subsystems.elevator.Elevator;
import frc.robot.subsystems.elevator.ElevatorAssembly;
import frc.robot.subsystems.elevator.ElevatorConfig;
import frc.robot.subsystems.elevator.ElevatorIOSim;
import frc.robot.subsystems.intake.Intake;
import frc.robot.subsystems.intake.IntakeAssembly;
import frc.robot.subsystems.intake.IntakeConfig;
import frc.robot.subsystems.intake.IntakeIOSim;
import frc.robot.subsystems.lights.Lights;
import frc.robot.subsystems.lights.LightsAssembly;
import frc.robot.subsystems.lights.LightsConfig;
import frc.robot.subsystems.power.PowerAssembly;
import frc.robot.subsystems.power.PowerIO;
import frc.robot.subsystems.power.PowerManager;
import frc.robot.subsystems.power.PowerManager.Load;
import frc.robot.subsystems.vision.Vision;
import frc.robot.subsystems.vision.VisionAssembly;
import frc.robot.subsystems.vision.VisionConfig;
import frc.robot.superstructure.GameContext;
import frc.robot.superstructure.GameContext.Feeding;
import frc.robot.superstructure.Superstructure;
import java.util.ArrayList;
import java.util.List;
import java.util.Objects;
import java.util.Optional;
import java.util.ServiceLoader;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import org.wpilib.command3.Scheduler;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.fields.Field;
import org.wpilib.system.Timer;

/**
 * 纯组合根：生产入口按运行模式装配模块，唯一的构造器负责连接依赖、安装绑定与寻路入口；周期入口与关闭协调在此。
 *
 * <p>生产和测试走同一个构造器，连接逻辑只有一份。两者的差别只在模块用什么 IO 创建：生产由各模块的 Assembly 按运行模式选择，测试用替身 IO。
 */
public final class RobotContainer implements AutoCloseable {
  /** 联盟的唯一来源：框架全局状态，未知保持 empty。 */
  private static final Supplier<Optional<Alliance>> ALLIANCE = MatchState::getAlliance;

  /** 只在 SIM 借出本次装配的模拟设备。设备所有权、控制请求和估计状态始终留在车上。 */
  public interface SimHardware extends AutoCloseable {
    record Tools(ArmIOSim.Ports arm, IntakeIOSim.Ports intake) {
      public Tools {
        Objects.requireNonNull(arm);
        Objects.requireNonNull(intake);
      }
    }

    record Ports(
        RobotVariant variant,
        DriveIOSim.Ports drive,
        ElevatorIOSim.Ports elevator,
        List<VisionAssembly.Port> cameras,
        int pdpAddress,
        Field field,
        Tools tools) {
      public Ports {
        if ((variant == RobotVariant.SUBZERO) != (tools != null)) {
          throw new IllegalArgumentException("车型与借出的机构端口不符");
        }

        cameras = List.copyOf(cameras);
      }
    }

    void connect(Ports ports);

    void beforeInputs(Feeding feeding);

    @Override
    void close();
  }

  static SimHardware loadSimHardware() {
    var services = ServiceLoader.load(SimHardware.class).stream().toList();

    if (services.size() != 1) {
      throw new IllegalStateException("SIM 需要唯一的设备接线，实际找到 " + services.size());
    }

    return services.getFirst().get();
  }

  /** 仅赛题车装配。手臂与进料机构必须成组出现。 */
  public record Mechanisms(Arm arm, Intake intake) {
    public Mechanisms {
      Objects.requireNonNull(arm);
      Objects.requireNonNull(intake);
    }
  }

  /** 生产和测试装配共用，默认车没有额外的赛题机构。 */
  public record Modules(
      Drive drive,
      DriverControls controls,
      Vision vision,
      FieldAssembly layout,
      FieldGrid grid,
      Navigator navigator,
      Elevator elevator,
      Lights lights,
      PowerIO powerIO,
      PowerState powerState,
      TalonFXLimitWriter limitWriter,
      SimHardware hardware,
      Mechanisms mechanisms) {}

  private final PoseState poseState;
  private final HealthState healthState;

  private final Drive drive;
  private final PowerManager power;
  private final TalonFXLimitWriter limitWriter;
  private final FieldAssembly field;
  private final SimHardware hardware;
  private final Vision vision;
  private final DriverControls controls;
  private final Elevator elevator;
  private final Mechanisms mechanisms;
  private final Lights lights;
  private final Superstructure superstructure;
  private final RobotComponentState robotComponentState;

  private final Navigator navigator;
  private final FieldGrid grid;
  private final GamePieceState gamePieceState;

  /** 唯一的构造器：连接各模块的依赖，安装常驻灯效、绑定与寻路入口。 */
  public RobotContainer(PoseState poseState, Modules modules) {
    this.poseState = poseState;
    this.drive = modules.drive();
    this.limitWriter = modules.limitWriter();
    this.controls = modules.controls();
    this.vision = modules.vision();
    this.field = modules.layout();
    this.hardware = modules.hardware();
    this.elevator = modules.elevator();
    this.lights = modules.lights();
    this.mechanisms = modules.mechanisms();

    var loads = new ArrayList<Supplier<Load>>();
    var issues = new ArrayList<Supplier<List<String>>>();
    loads.add(drive::powerUsage);
    loads.add(elevator::powerUsage);
    issues.add(drive::limitReadIssues);
    issues.add(elevator::limitReadIssues);

    if (mechanisms == null) {
      superstructure = new Superstructure(elevator);
      robotComponentState = new RobotComponentState(elevator::positionMeters);
      gamePieceState = new GamePieceState(poseState, List.of());
    } else {
      var arm = mechanisms.arm();
      var intake = mechanisms.intake();
      var game =
          new GameContext(
              arm,
              intake,
              controls::connected,
              controls::requested,
              () -> ReefGeometry.sense(poseState.getPose(), alliance(), poseState.precise()),
              RobotState::isTeleopEnabled);
      superstructure = new Superstructure(elevator, game);
      loads.add(arm::powerUsage);
      loads.add(intake::powerUsage);
      issues.add(arm::limitReadIssues);
      issues.add(intake::limitReadIssues);
      issues.add(superstructure::gameIssues);
      robotComponentState = new RobotComponentState(elevator, arm, intake);
      gamePieceState =
          new GamePieceState(poseState, robotComponentState.pieces(superstructure::heldPiece));
    }

    power =
        new PowerManager(
            modules.powerIO(),
            Timer::getTimestamp,
            modules.powerState(),
            superstructure::powerIntent,
            loads);

    healthState =
        new HealthState(
            poseState,
            elevator::faultReason,
            vision::disconnectedCameras,
            () -> RobotState.isTeleopEnabled() && !controls.connected(),
            issues);

    grid = modules.grid();
    navigator = modules.navigator();
    PoseController.publishTunables();

    lights.installPersistent(this::alliance, poseState::healthy, poseState::precise);
    ControlBindings.install(this);
  }

  /** 生产装配：按运行模式调用各模块的 Assembly，再交给构造器连接。 */
  public static RobotContainer create(
      Mode mode,
      RobotVariant variant,
      DriveConfig driveConfig,
      VisionConfig visionConfig,
      LightsConfig lightsConfig,
      ElevatorConfig elevatorConfig,
      FieldAssembly layout) {
    // PoseState 先于底盘创建：底盘每周期向它发布一次状态。
    var poseState = new PoseState(Timer::getTimestamp);
    var powerState = new PowerState();
    TalonFXLimitWriter limitWriter = null;

    if (mode != Mode.REPLAY) {
      limitWriter = new TalonFXLimitWriter();
    }

    Drive drive = null;
    Vision vision = null;
    Lights lights = null;
    Elevator elevator = null;
    Arm arm = null;
    Intake intake = null;
    PowerIO power = null;
    SimHardware hardware = null;

    try {
      var chassis =
          DriveAssembly.create(
              mode, driveConfig, Timer::getTimestamp, poseState, powerState, limitWriter);
      drive = chassis.drive();

      var cameras =
          VisionAssembly.create(mode, visionConfig, layout.field(), drive, Timer::getTimestamp);
      vision = cameras.vision();
      lights = LightsAssembly.create(mode, lightsConfig, Timer::getTimestamp).lights();
      var controls = ControlsAssembly.create(mode, variant, ALLIANCE);

      var lift =
          ElevatorAssembly.create(
              mode, elevatorConfig, RobotState::isEnabled, powerState, limitWriter);
      elevator = lift.elevator();

      Mechanisms mechanisms = null;
      SimHardware.Tools tools = null;

      if (variant == RobotVariant.SUBZERO) {
        var swing =
            ArmAssembly.create(
                mode, ArmConfig.subzero(), RobotState::isEnabled, powerState, limitWriter);
        arm = swing.arm();
        var pickup =
            IntakeAssembly.create(
                mode, IntakeConfig.subzero(), RobotState::isEnabled, powerState, limitWriter);
        intake = pickup.intake();
        mechanisms = new Mechanisms(arm, intake);

        if (mode == Mode.SIM) {
          tools =
              new SimHardware.Tools(
                  ((ArmIOSim) swing.io()).ports(), ((IntakeIOSim) pickup.io()).ports());
        }
      }

      power = PowerAssembly.createIO(mode);

      if (mode == Mode.SIM) {
        hardware = loadSimHardware();
        hardware.connect(
            new SimHardware.Ports(
                variant,
                ((DriveIOSim) chassis.io()).ports(),
                ((ElevatorIOSim) lift.io()).ports(),
                cameras.ports(),
                PowerAssembly.simulatedAddress(),
                layout.field(),
                tools));
      }

      var grid = layout.loadGrid(mode);
      var model = drive.driveModel();
      var config =
          TrajectoryConfig.fromDriveLimits(
              Drive.robotConfig(model),
              model.maxVelocity(),
              model.maxOmega(),
              model.maxSteerRate());
      var planner = RoutePlanner.create(grid, config, mode == Mode.REPLAY);
      var navigator = new Navigator(drive, poseState, layout.field(), planner, Timer::getTimestamp);

      if (grid.ready() && mode != Mode.REPLAY) {
        navigator.warmUp();
      }

      return new RobotContainer(
          poseState,
          new Modules(
              drive,
              controls,
              vision,
              layout,
              grid,
              navigator,
              elevator,
              lights,
              power,
              powerState,
              limitWriter,
              hardware,
              mechanisms));
    } catch (RuntimeException | Error failure) {
      // 逆序关闭已建资源。即便一项释放失败，也会停底盘线程并恢复桌面电压。
      try (var distribution = power;
          var chassis = drive;
          var lift = elevator;
          var swing = arm;
          var pickup = intake;
          var leds = lights;
          var cameras = vision;
          var writer = limitWriter;
          var devices = hardware) {
        throw failure;
      }
    }
  }

  /** 位姿状态：位姿、速度和定位健康状态从这里读。 */
  public PoseState poseState() {
    return poseState;
  }

  public HealthState healthState() {
    return healthState;
  }

  public Field field() {
    return field.field();
  }

  public FieldGrid navigationGrid() {
    return grid;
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

  public Elevator elevator() {
    return elevator;
  }

  public Superstructure superstructure() {
    return superstructure;
  }

  public Navigator navigator() {
    return navigator;
  }

  /** 提供系统时钟。 */
  public DoubleSupplier now() {
    return Timer::getTimestamp;
  }

  /** 读取当前联盟。 */
  public Optional<Alliance> alliance() {
    return ALLIANCE.get();
  }

  /** 固定顺序独立于调度器，保证输入先于调度。 */
  public void beforeScheduler() {
    if (hardware != null) {
      hardware.beforeInputs(superstructure.feeding());
    }

    controls.update();
    elevator.readInputs();

    if (mechanisms != null) {
      mechanisms.arm().readInputs();
      mechanisms.intake().readInputs();
    }

    // 先更新里程计、再融合视觉：视觉按曝光时刻取历史位姿，需要本周期的轮组批次已在历史里。
    drive.readInputs();
    vision.updateInputs();

    // 本周期的里程计和视觉融合都已完成，发布一次状态；调度和输出阶段读到的都是这一份。
    drive.publishState();
    navigator.readInputs();
    power.readInputs();
    lights.readInputs();
    drive.stopIfUnhealthy();
  }

  public void afterScheduler() {
    // 调度器可能刚切换电梯动作。合并最新需求与本拍保护结果，让底盘和电梯按同一档位限流。
    power.publishState();
    drive.writeOutputs();
    elevator.writeOutputs();

    if (mechanisms != null) {
      mechanisms.arm().writeOutputs();
      mechanisms.intake().writeOutputs();
    }

    // 持久灯效续租在 Lights.render 内部完成；机器人组件和道具状态在末端更新。
    lights.render();
    robotComponentState.update();
    gamePieceState.update();
    superstructure.publishStatus();
    healthState.update();
  }

  public void modeChanged() {
    lights.modeChanged();
    elevator.handleDisabled();

    if (mechanisms != null) {
      mechanisms.arm().handleDisabled();
      mechanisms.intake().handleDisabled();
    }
  }

  @Override
  public void close() {
    // 先取消命令，停设备模拟，再等待在途配置并关闭 IO。
    Arm arm = null;
    Intake intake = null;

    if (mechanisms != null) {
      arm = mechanisms.arm();
      intake = mechanisms.intake();
    }

    try (power;
        drive;
        elevator;
        var swing = arm;
        var pickup = intake;
        lights;
        vision;
        limitWriter;
        hardware) {
      navigator.stop();
      var scheduler = Scheduler.getDefault();
      scheduler.getRunningCommandsFor(drive).forEach(scheduler::cancel);
      scheduler.getRunningCommandsFor(elevator).forEach(scheduler::cancel);
    } finally {
      PoseController.removeTunables();
    }
  }
}
