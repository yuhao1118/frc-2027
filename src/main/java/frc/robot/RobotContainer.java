// 纯组合根：生产入口按运行模式调用各模块的 Assembly，再用唯一的构造器连接依赖、安装绑定与寻路入口。
// 灯效语义效果归 Lights，绑定归 ControlBindings，寻路由各命令调度，上层流程归 Superstructure。
// 全局状态（PoseState、GamePieceState）在此创建，PoseState 先于底盘装配；联盟与时间由容器统一暴露入口。
package frc.robot;

import frc.robot.Constants.Mode;
import frc.robot.controls.ControlBindings;
import frc.robot.controls.DriverControls;
import frc.robot.controls.DriverIO;
import frc.robot.controls.DriverIOGamepad;
import frc.robot.field.FieldAssembly;
import frc.robot.field.FieldDefinition;
import frc.robot.field.FieldNavigationGrid;
import frc.robot.lib.hardware.ctre.TalonFXLimitWriter;
import frc.robot.pathplanning.PathPlannerBridge;
import frc.robot.robotstate.GamePieceState;
import frc.robot.robotstate.HealthState;
import frc.robot.robotstate.ObstacleState;
import frc.robot.robotstate.PoseState;
import frc.robot.robotstate.PowerState;
import frc.robot.robotstate.RobotComponentState;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.DriveAssembly;
import frc.robot.subsystems.drive.DriveConfig;
import frc.robot.subsystems.drive.DriveIOSim;
import frc.robot.subsystems.elevator.Elevator;
import frc.robot.subsystems.elevator.ElevatorAssembly;
import frc.robot.subsystems.elevator.ElevatorConfig;
import frc.robot.subsystems.elevator.ElevatorIOSim;
import frc.robot.subsystems.lights.Lights;
import frc.robot.subsystems.lights.LightsAssembly;
import frc.robot.subsystems.lights.LightsConfig;
import frc.robot.subsystems.power.PowerAssembly;
import frc.robot.subsystems.power.PowerIO;
import frc.robot.subsystems.power.PowerManager;
import frc.robot.subsystems.vision.Vision;
import frc.robot.subsystems.vision.VisionAssembly;
import frc.robot.subsystems.vision.VisionConfig;
import frc.robot.superstructure.Superstructure;
import java.util.List;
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
    VisionConfig configureCameras(VisionConfig config);

    void connect(
        DriveIOSim.Ports drive,
        ElevatorIOSim.Ports elevator,
        List<VisionAssembly.Port> cameras,
        int pdpAddress,
        Field field);

    void beforeInputs();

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

  record Configs(
      Mode mode,
      DriveConfig drive,
      VisionConfig vision,
      LightsConfig lights,
      ElevatorConfig elevator) {

    // 实车按代号选配置。SIM 和 REPLAY 共用 CombatA 的双电压基线。
    static Configs forMode(Mode mode) {
      if (mode == Mode.COMBAT_B) {
        return new Configs(
            mode,
            DriveConfig.combatB(),
            VisionConfig.combatB(),
            LightsConfig.combatB(),
            ElevatorConfig.combatB());
      }

      return new Configs(
          mode,
          DriveConfig.combatA(),
          VisionConfig.combatA(),
          LightsConfig.combatA(),
          ElevatorConfig.combatA());
    }
  }

  /** 仅在启动期间逐项装配。先建共享状态，设备创建后立即登记，以便中途失败时关闭。 */
  static final class Modules {
    final PoseState poseState = new PoseState(Timer::getTimestamp);
    final ObstacleState obstacles = new ObstacleState();
    final GamePieceState gamePieces = new GamePieceState(poseState, List.of());
    final PowerState powerState = new PowerState();

    TalonFXLimitWriter limitWriter;
    Drive drive;
    Vision vision;
    Lights lights;
    DriverControls controls;
    Elevator elevator;
    PowerIO powerIO;
    SimHardware hardware;
  }

  private final PoseState poseState;
  private final HealthState healthState;

  private final Drive drive;
  private final PowerManager power;
  private final TalonFXLimitWriter limitWriter;
  private final FieldDefinition fieldDefinition;
  private final SimHardware hardware;
  private final Vision vision;
  private final DriverControls controls;
  private final Elevator elevator;
  private final Lights lights;
  private final Superstructure superstructure;
  private final RobotComponentState robotComponentState;

  private final PathPlannerBridge pathPlanner;
  private final GamePieceState gamePieceState;

  /** 唯一的构造器：连接各模块的依赖，安装常驻灯效、绑定与寻路入口。 */
  RobotContainer(Modules modules, FieldAssembly layout, FieldNavigationGrid grid) {
    this.poseState = modules.poseState;
    this.drive = modules.drive;
    this.limitWriter = modules.limitWriter;
    this.controls = modules.controls;
    this.vision = modules.vision;
    this.fieldDefinition = layout.definition();
    this.hardware = modules.hardware;
    this.elevator = modules.elevator;
    this.lights = modules.lights;

    this.superstructure = new Superstructure(elevator);
    this.power =
        new PowerManager(
            modules.powerIO,
            Timer::getTimestamp,
            modules.powerState,
            superstructure::powerIntent,
            List.of(drive::powerUsage, elevator::powerUsage));

    this.healthState =
        new HealthState(
            poseState,
            elevator::faultReason,
            vision::disconnectedCameras,
            () -> RobotState.isTeleopEnabled() && !controls.connected(),
            List.of(drive::limitReadIssues, elevator::limitReadIssues));
    this.robotComponentState = new RobotComponentState(elevator::positionMeters);

    this.gamePieceState = modules.gamePieces;

    pathPlanner =
        new PathPlannerBridge(drive, poseState, modules.obstacles, layout.field(), grid, now());

    lights.installPersistent(this::alliance, poseState::healthy, poseState::precise);
    ControlBindings.install(this);
  }

  /** 生产装配：按运行模式调用各模块的 Assembly，再交给构造器连接。 */
  static RobotContainer create(Configs configs, FieldAssembly layout) {
    var mode = configs.mode();
    var modules = new Modules();
    if (mode != Mode.REPLAY) {
      modules.limitWriter = new TalonFXLimitWriter();
    }

    try {
      var chassis =
          DriveAssembly.create(
              mode, configs.drive(), modules.poseState, modules.powerState, modules.limitWriter);
      modules.drive = chassis.drive();

      var visionConfig = configs.vision();
      if (mode == Mode.SIM) {
        modules.hardware = loadSimHardware();
        visionConfig = modules.hardware.configureCameras(visionConfig);
      }
      var cameras =
          VisionAssembly.create(
              mode,
              visionConfig,
              layout.field(),
              modules.drive,
              modules.poseState,
              modules.obstacles::acceptObservation,
              modules.gamePieces::acceptObservation);
      modules.vision = cameras.vision();
      modules.lights = LightsAssembly.create(mode, configs.lights());

      DriverIO driverIO;
      if (mode == Mode.REPLAY) {
        driverIO = new DriverIO() {};
      } else {
        driverIO = new DriverIOGamepad(0);
      }
      modules.controls = new DriverControls(driverIO, ALLIANCE);

      var lift =
          ElevatorAssembly.create(
              mode, configs.elevator(), modules.powerState, modules.limitWriter);
      modules.elevator = lift.elevator();
      modules.powerIO = PowerAssembly.createIO(mode);

      if (mode == Mode.SIM) {
        modules.hardware.connect(
            chassis.ports().orElseThrow(),
            lift.ports().orElseThrow(),
            cameras.ports(),
            PowerAssembly.simulatedAddress(),
            layout.field());
      }

      return new RobotContainer(modules, layout, layout.loadGrid(mode));
    } catch (RuntimeException | Error failure) {
      // 逆序关闭已建资源。即便一项释放失败，也会停底盘线程并恢复桌面电压。
      try (var distribution = modules.powerIO;
          var chassis = modules.drive;
          var lift = modules.elevator;
          var leds = modules.lights;
          var cameras = modules.vision;
          var writer = modules.limitWriter;
          var devices = modules.hardware) {
        throw failure;
      }
    }
  }

  /** 位姿状态：位姿、速度和定位健康状态从这里读。 */
  public PoseState poseState() {
    return poseState;
  }

  public GamePieceState gamePieceState() {
    return gamePieceState;
  }

  public HealthState healthState() {
    return healthState;
  }

  public FieldDefinition fieldDefinition() {
    return fieldDefinition;
  }

  public Drive drive() {
    return drive;
  }

  public Lights lights() {
    return lights;
  }

  public DriverControls controls() {
    return controls;
  }

  public Superstructure superstructure() {
    return superstructure;
  }

  public PathPlannerBridge pathPlanner() {
    return pathPlanner;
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
      hardware.beforeInputs();
    }

    controls.update();
    elevator.readInputs();

    // 先更新里程计、再融合视觉：视觉按曝光时刻取历史位姿，需要本周期的轮组批次已在历史里。
    drive.readInputs();
    vision.updateInputs();

    // 先用本拍观测更新全场占用，再调度命令。
    pathPlanner.updateDynamicObstacles();
    power.readInputs();
    lights.readInputs();
    drive.stopIfUnhealthy();
  }

  public void afterScheduler() {
    // 调度器可能刚切换电梯动作。合并最新需求与本拍保护结果，让底盘和电梯按同一档位限流。
    power.publishState();
    drive.writeOutputs();
    elevator.writeOutputs();

    // 持久灯效续租在 Lights.render 内部完成；机器人组件和车载挂点在末端更新。
    lights.render();
    robotComponentState.update();
    gamePieceState.update();
    superstructure.publishStatus();
    healthState.update();
  }

  public void modeChanged() {
    lights.modeChanged();
    elevator.handleDisabled();
  }

  @Override
  public void close() {
    // 先取消命令，停设备模拟，再等待在途配置并关闭 IO。
    try (power;
        drive;
        pathPlanner;
        elevator;
        lights;
        vision;
        limitWriter;
        hardware) {
      var scheduler = Scheduler.getDefault();
      scheduler.getRunningCommandsFor(drive).forEach(scheduler::cancel);
      scheduler.getRunningCommandsFor(elevator).forEach(scheduler::cancel);
    }
  }
}
