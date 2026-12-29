// 通过真实调度器验证 RobotContainer 的驾驶绑定及资源优先级。
// 使用注入输入与模拟底盘，避免直接调用命令执行来替代绑定验收。
package frc.robot;

import static frc.robot.pathplanning.execution.ExecutionLog.Source.AUTONOMOUS;
import static org.junit.jupiter.api.Assertions.*;

import frc.robot.commands.drive.TeleopDrive;
import frc.robot.controls.ControlsAssembly;
import frc.robot.controls.DriverControls;
import frc.robot.controls.DriverIO;
import frc.robot.field.FieldAssembly;
import frc.robot.field.FieldConstants;
import frc.robot.field.NavigationFixture;
import frc.robot.pathplanning.Navigator;
import frc.robot.pathplanning.input.ChoreoWaypoints.Point;
import frc.robot.pathplanning.planner.PathfindingRig;
import frc.robot.robotstate.PoseState;
import frc.robot.robotstate.PowerState;
import frc.robot.subsystems.arm.Arm;
import frc.robot.subsystems.arm.ArmConfig;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.DriveConfig;
import frc.robot.subsystems.elevator.Elevator;
import frc.robot.subsystems.elevator.ElevatorConfig;
import frc.robot.subsystems.intake.Intake;
import frc.robot.subsystems.intake.IntakeConfig;
import frc.robot.subsystems.lights.Lights;
import frc.robot.subsystems.lights.LightsConfig;
import frc.robot.subsystems.lights.LightsIOSim;
import frc.robot.subsystems.power.PowerIO;
import frc.robot.subsystems.power.PowerProfile;
import frc.robot.subsystems.vision.Vision;
import frc.robot.subsystems.vision.VisionIO;
import frc.robot.superstructure.Superstructure.Action;
import frc.robot.superstructure.Superstructure.Goal;
import frc.robot.superstructure.Superstructure.Status;
import frc.robot.support.FakeArmIO;
import frc.robot.support.FakeDriveIO;
import frc.robot.support.FakeElevatorIO;
import frc.robot.support.FakeIntakeIO;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.Gamepad.Button;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.driverstation.internal.DriverStationBackend;
import org.wpilib.hardware.hal.AllianceStationID;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.system.DCMotor;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.SimHooks;
import org.wpilib.system.Timer;
import org.wpilib.tunable.MockTunableBackend;
import org.wpilib.tunable.TunableRegistry;

/**
 * Exercises production bindings through the default Scheduler, rather than calling run directly.
 */
class RobotContainerTest {
  private static final class Driver implements DriverIO {
    boolean connected = true;
    boolean lock;
    boolean reset;
    boolean slow;
    boolean robotRelative;
    boolean align;
    boolean lateral;
    boolean heading;
    boolean pathfind;
    double turn;
    boolean up;
    double left;
    double forward = 1;

    @Override
    public void updateInputs(DriverIOInputs inputs) {
      inputs.connected = connected;
      inputs.dpadUp = up;
      inputs.forward = forward;
      inputs.xLock = lock;
      inputs.resetForward = reset;
      inputs.slow = slow;
      inputs.robotRelative = robotRelative;
      inputs.alignPose = align;
      inputs.lateralAlign = lateral;
      inputs.holdHeading = heading;
      inputs.pathfind = pathfind;
      inputs.turn = turn;
      inputs.left = left;
    }
  }

  private final Scheduler scheduler = Scheduler.getDefault();
  private PathfindingRig pathfinding;

  private FieldAssembly layout;
  private Driver driver;
  private DriverControls controls;
  private FakeDriveIO io;
  private FakeElevatorIO elevatorIO;
  private PoseState poseState;
  private Drive drive;
  private RobotContainer container;

  private int cameraReads;
  private boolean cameraConnected = true;
  private double volts = 12;
  private final PowerState powerState = new PowerState();

  @BeforeAll
  static void initializeHal() {
    assertTrue(HAL.initialize());

    // Alpha 8 masks the robot mode until TimedRobot signals the end of initialization.
    // This scheduler-only test has no TimedRobot.startCompetition(), so signal it explicitly.
    DriverStationBackend.observeUserProgramStarting();
  }

  @BeforeEach
  void setUp() {
    startContainer("practice", "practice");
  }

  private void startContainer(String world, String map) {
    driver = new Driver();
    startContainer(world, map, new DriverControls(driver, MatchState::getAlliance), null);
  }

  private void startContainer(
      String world, String map, DriverControls input, RobotContainer.Mechanisms mechanisms) {
    scheduler.cancelAll();
    SimHooks.pauseTiming();

    // v3 绑定的作用域取创建时的机器人模式。与实车的初始化阶段一样，DS 模式未知时构造容器，
    // 默认命令和按钮绑定才是全局作用域；使能中创建的绑定会在离开该模式时被移除。
    setMode(RobotMode.UNKNOWN, false);

    // 联盟由框架 DriverStation 提供；每个用例从未知开始，避免静态 DS 状态跨用例污染。
    setAlliance(AllianceStationID.UNKNOWN);

    controls = input;

    io = new FakeDriveIO();
    poseState = new PoseState(Timer::getTimestamp);
    PowerIO power =
        (inputs, amps) -> {
          inputs.voltageVolts = volts;
          inputs.connected = true;
        };

    drive =
        new Drive(
            io,
            DriveConfig.combatA(),
            RobotState::isDisabled,
            Timer::getTimestamp,
            poseState,
            powerState);

    elevatorIO = new FakeElevatorIO();
    var elevatorConfig = ElevatorConfig.combatA();
    var elevator = new Elevator(elevatorIO, elevatorConfig, RobotState::isEnabled, powerState);

    // 与生产走同一个构造器：这里只用替身 IO 建好各模块，连接逻辑不再另写一份。
    layout = NavigationFixture.layout(world);
    var grid = NavigationFixture.load(world, map);
    pathfinding = new PathfindingRig(grid);
    var field = layout.field();
    var vision =
        new Vision(
            new VisionIO() {
              @Override
              public void updateInputs(VisionIOInputs inputs) {
                cameraReads++;
                inputs.setCamera("front-left", cameraConnected, new int[0], 0, new CameraFrame[0]);
              }
            },
            field,
            drive,
            Timer::getTimestamp);

    var lightsConfig = LightsConfig.combatA();
    var lights = new Lights(new LightsIOSim(lightsConfig), lightsConfig, Timer::getTimestamp);

    TunableRegistry.registerBackend("/Pathfinding", new MockTunableBackend());
    container =
        new RobotContainer(
            poseState,
            new RobotContainer.Modules(
                drive,
                controls,
                vision,
                layout,
                grid,
                new Navigator(drive, poseState, field, pathfinding.planner, Timer::getTimestamp),
                elevator,
                lights,
                power,
                powerState,
                null,
                null,
                mechanisms));
    setMode(RobotMode.TELEOPERATED, true);
  }

  @AfterEach
  void cleanUp() {
    scheduler.cancelAll();

    if (container != null) {
      container.close();
    }
    TunableRegistry.reset();

    if (layout != null) {
      layout.close();
    }

    setAlliance(AllianceStationID.UNKNOWN);
    setMode(RobotMode.TELEOPERATED, false);
    SimHooks.resumeTiming();
  }

  private void tick() {
    SimHooks.stepTiming(Constants.LOOP_PERIOD_SECONDS);
    container.beforeScheduler();
    scheduler.run();
  }

  private void cycle() {
    tick();
    container.afterScheduler();
  }

  @Test
  void publishesAfterSchedulerAndAppliesToIdleMechanisms() {
    var root = container.superstructure();
    scheduler.schedule(root.buildRootGraph());
    cycle();

    assertEquals(55, powerState.getSnapshot().motors().amps());
    assertEquals(10, powerState.getSnapshot().motors().valid());
    assertTrue(io.driveCap.isEmpty());

    var up = root.request(Goal.UPPER);

    for (int i = 0; i < 5 && root.powerIntent() == PowerProfile.NORMAL; i++) {
      cycle();
    }

    assertEquals(PowerProfile.ELEVATOR_UP, powerState.getProfile());
    assertEquals(40, io.driveCap.orElseThrow());
    assertTrue(io.steerCap.isEmpty());
    assertTrue(elevatorIO.cap.isEmpty());

    up.withdraw();
    cycle();

    assertEquals(PowerProfile.NORMAL, powerState.getProfile());
    assertTrue(io.driveCap.isEmpty());

    int count = io.submissions;
    setMode(RobotMode.TELEOPERATED, false);

    for (int i = 0; i < 1000; i++) {
      cycle();
    }

    assertEquals(count + 1000, io.submissions);
    assertEquals(io.submissions, elevatorIO.submissions);
  }

  @Test
  void driverButtonGivesPriorityOnlyUntilArrival() {
    var root = container.superstructure();
    scheduler.schedule(root.buildRootGraph());
    cycle();
    driver.up = true;

    for (int i = 0; i < 5; i++) {
      cycle();
    }

    assertEquals(PowerProfile.ELEVATOR_UP, powerState.getProfile());
    assertEquals(40, io.driveCap.orElseThrow());

    elevatorIO.positionMeters = elevatorIO.targetMeters;

    for (int i = 0; i < 35; i++) {
      cycle();
    }

    assertEquals(PowerProfile.NORMAL, powerState.getProfile());
    assertTrue(io.driveCap.isEmpty());
    assertTrue(driver.up);
  }

  @Test
  void pressureWinsOnFirstTickOfMoveAndSurvivesDisable() {
    var root = container.superstructure();
    scheduler.schedule(root.buildRootGraph());
    cycle();
    root.requestUpper();
    volts = 10.1;

    for (int i = 0; i < 5; i++) {
      cycle();

      assertEquals(PowerProfile.CRITICAL, powerState.getProfile());
      assertEquals(30, io.driveCap.orElseThrow());
      assertEquals(6, io.steerCap.orElseThrow());
      assertEquals(14, elevatorIO.cap.orElseThrow());
    }

    assertEquals(PowerProfile.ELEVATOR_UP, powerState.getSnapshot().intent());

    volts = 12;
    setMode(RobotMode.TELEOPERATED, false);
    container.modeChanged();
    cycle();

    assertEquals(PowerProfile.CRITICAL, powerState.getProfile());
    assertEquals(PowerProfile.NORMAL, powerState.getSnapshot().intent());

    for (int i = 0; i < 201; i++) {
      cycle();
    }

    assertEquals(40, io.driveCap.orElseThrow());
    assertEquals(8, io.steerCap.orElseThrow());
    assertEquals(24, elevatorIO.cap.orElseThrow());

    for (int i = 0; i < 202; i++) {
      cycle();
    }

    assertTrue(io.driveCap.isEmpty());
    assertTrue(io.steerCap.isEmpty());
    assertTrue(elevatorIO.cap.isEmpty());
  }

  private void startDriving() {
    for (int i = 0; i < 300; i++) {
      tick();
    }

    assertInstanceOf(TeleopDrive.class, owner());
  }

  /** 当前占用底盘的命令。 */
  private List<Command> owners() {
    return scheduler.getRunningCommandsFor(drive);
  }

  /** 底盘只被一个命令占用时返回它。 */
  private Command owner() {
    var owners = owners();
    assertEquals(1, owners.size());

    return owners.get(0);
  }

  private static void setMode(RobotMode mode, boolean enabled) {
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setRobotMode(mode);
    DriverStationSim.setEnabled(enabled);
    DriverStationSim.notifyNewData();
  }

  // 设置 DS 联盟并刷新后端，使 MatchState.getAlliance 立即可见。
  private static void setAlliance(AllianceStationID id) {
    DriverStationSim.setAllianceStationId(id);
    DriverStationSim.notifyNewData();
    DriverStationBackend.refreshData();
  }

  @Test
  void healthUsesSnapshotsAndOnlyRequiresDriverInTeleop() {
    driver.connected = false;
    elevatorIO.initialized = false;
    tick();
    int reads = io.reads;
    container.afterScheduler();

    assertEquals(reads, io.reads);
    assertEquals(List.of("DRIVER_DISCONNECTED"), container.healthState().getIssues());

    setMode(RobotMode.AUTONOMOUS, true);
    tick();
    container.afterScheduler();

    assertTrue(container.healthState().getIssues().isEmpty());

    elevatorIO.connected = false;
    tick();
    container.afterScheduler();

    assertEquals(List.of("ELEVATOR_DISCONNECTED"), container.healthState().getIssues());

    cameraConnected = false;
    io.odometryValid = false;
    cycle();
    var faults = container.healthState().getIssues();

    assertEquals(
        List.of("POSE_UNHEALTHY", "ELEVATOR_DISCONNECTED", "CAMERA_DISCONNECTED/front-left"),
        faults);

    cameraConnected = true;
    io.odometryValid = true;
    cycle();

    assertEquals(List.of("ELEVATOR_DISCONNECTED"), container.healthState().getIssues());
    assertEquals(3, faults.size());
  }

  @Test
  void healthReportsEachLimitReadFailureInMotorOrderAlongsideExistingFaults() {
    Arrays.fill(io.limitStatus, "BASELINE_RxTimeout");
    Arrays.fill(elevatorIO.limitStatus, "BASELINE_ConfigFailed");
    elevatorIO.resetTimedOut = true;
    cycle();
    var issues = container.healthState().getIssues();

    assertEquals(
        List.of(
            "ELEVATOR_RESET_TIMEOUT",
            "DRIVE_LIMIT_READ_FAILED/FL_DRIVE/RxTimeout",
            "DRIVE_LIMIT_READ_FAILED/FR_DRIVE/RxTimeout",
            "DRIVE_LIMIT_READ_FAILED/BL_DRIVE/RxTimeout",
            "DRIVE_LIMIT_READ_FAILED/BR_DRIVE/RxTimeout",
            "DRIVE_LIMIT_READ_FAILED/FL_STEER/RxTimeout",
            "DRIVE_LIMIT_READ_FAILED/FR_STEER/RxTimeout",
            "DRIVE_LIMIT_READ_FAILED/BL_STEER/RxTimeout",
            "DRIVE_LIMIT_READ_FAILED/BR_STEER/RxTimeout",
            "ELEVATOR_LIMIT_READ_FAILED/LEADER/ConfigFailed",
            "ELEVATOR_LIMIT_READ_FAILED/FOLLOWER/ConfigFailed"),
        issues);

    cycle();
    assertSame(issues, container.healthState().getIssues());
  }

  @Test
  void limitReadIssuesDoNotBlockDrivingOrElevatorRequests() {
    io.limitStatus[4] = "BASELINE_RxTimeout";
    elevatorIO.limitStatus[1] = "BASELINE_ConfigFailed";
    var root = container.superstructure();
    scheduler.schedule(root.buildRootGraph());
    cycle();
    root.requestUpper();

    for (int i = 0; i < 5; i++) {
      cycle();
    }

    assertEquals(
        List.of(
            "DRIVE_LIMIT_READ_FAILED/FL_STEER/RxTimeout",
            "ELEVATOR_LIMIT_READ_FAILED/FOLLOWER/ConfigFailed"),
        container.healthState().getIssues());
    assertEquals(PowerProfile.ELEVATOR_UP, powerState.getProfile());
    assertEquals(40, io.driveCap.orElseThrow());
    assertFalse(elevatorIO.stopped);
    assertFalse(io.stopped);
    assertTrue(io.requestedVelocity.vx > 0);
  }

  // FakeDriveIO 由轮组目标反算车速。12 V 下轮组正转的上限还受 FOC 模型可用扭矩限制。
  private double forwardWheelSpeedLimit() {
    var model = drive.driveModel();
    var motor = DCMotor.getKrakenX60Foc(1).withReduction(model.driveRatio());
    return Math.min(model.maxVelocity(), motor.getVelocity(0, 12) * model.wheelRadiusMeters());
  }

  @Test
  void defaultCommandUsesFreshInputsAndStopsWhenDisconnected() {
    startDriving();
    var model = drive.driveModel();
    var request = controls.driveRequest().velocityIn(model, Rotation2d.ZERO);

    assertEquals(model.maxVelocity(), request.vx, 1e-9);
    assertEquals(forwardWheelSpeedLimit(), io.requestedVelocity.vx, .03);

    driver.slow = true;

    for (int i = 0; i < 120; i++) {
      tick();
    }

    assertEquals(drive.driveModel().maxVelocity() * 0.25, io.requestedVelocity.vx, .03);

    driver.connected = false;
    tick();

    assertTrue(io.stopped);

    driver.connected = true;
    tick();

    assertFalse(io.stopped);
  }

  @Test
  void lockPreemptsDefaultAndReleaseRestoresDriving() {
    startDriving();
    driver.lock = true;
    tick();

    assertEquals("LockWheels", owner().name());
    assertTrue(io.locked);
    assertEquals(0, io.requestedVelocity.vx, 1e-9);

    // v3 在触发器轮询之后的同一周期调度默认命令，释放锁轮当周期就恢复驾驶。
    driver.lock = false;
    tick();

    assertInstanceOf(TeleopDrive.class, owner());
    assertTrue(io.requestedVelocity.vx > 0);
  }

  @Test
  void startLeavesLockAloneAndDisconnectCancelsLock() {
    startDriving();
    driver.lock = true;
    driver.reset = true;
    tick();
    var owner = owner();

    assertEquals("LockWheels", owner.name());

    tick();
    assertSame(owner, owner());

    driver.connected = false;
    tick();
    tick();

    assertFalse(scheduler.isRunning(owner));
    assertTrue(io.stopped);
  }

  @Test
  void alignUnknownAllianceHoldsAndStopsReleaseRestoresDriving() {
    // 未知联盟按住对位只停车不伪造蓝方目标；释放后默认驾驶恢复。
    startDriving();
    assertTrue(io.requestedVelocity.vx > 0);

    driver.align = true;

    for (int i = 0; i < 5; i++) {
      tick();

      // Drive 资源由非 TeleopDrive 命令持有且持续运行，请求速度停/零。
      var owners = owners();

      assertFalse(owners.isEmpty());
      assertTrue(owners.stream().noneMatch(command -> command instanceof TeleopDrive));
      assertEquals(0, io.requestedVelocity.vx, 1e-9);
      assertTrue(io.stopped);
    }

    driver.align = false;
    tick();

    assertInstanceOf(TeleopDrive.class, owner());
    assertTrue(io.requestedVelocity.vx > 0);
  }

  @Test
  void startAndLeftBumperNeverRotateTheFieldOrInterruptTheDriver() {
    var pose = new Pose2d(2, 3, Rotation2d.CCW_90DEG);
    drive.resetPose(pose);
    setAlliance(AllianceStationID.BLUE_2);
    startDriving();
    var driving = owner();

    assertInstanceOf(TeleopDrive.class, driving);

    for (int buttons : new int[] {1, 0, 2, 3, 0}) {
      driver.reset = (buttons & 1) != 0;
      driver.robotRelative = (buttons & 2) != 0;
      tick();

      assertSame(driving, owner());
      assertEquals(pose, poseState.getPose());
      assertEquals(Rotation2d.ZERO, controls.driveRequest().forwardDirection());
      assertEquals(-forwardWheelSpeedLimit(), io.requestedVelocity.vy, .03);
      assertEquals(0, io.requestedVelocity.vx, 1e-6);
    }

    driver.heading = true;
    tick();
    var heading =
        owners().stream().filter(c -> c.name().equals("HoldHeading")).findFirst().orElseThrow();

    // 默认命令退场后 generator 以实测速度重新起步。
    for (int i = 0; i < 300; i++) {
      tick();
    }

    driver.reset = true;
    driver.robotRelative = true;
    tick();

    assertTrue(scheduler.isRunning(heading));
    assertEquals(-forwardWheelSpeedLimit(), io.requestedVelocity.vy, .03);
  }

  @Test
  void allianceSetsFieldDirectionAcrossDisableAndReconnect() {
    assertTrue(container.alliance().isEmpty());

    setMode(RobotMode.TELEOPERATED, false);
    driver.reset = true;
    driver.robotRelative = true;
    tick();
    setMode(RobotMode.TELEOPERATED, true);

    for (var station :
        List.of(AllianceStationID.RED_1, AllianceStationID.BLUE_2, AllianceStationID.UNKNOWN)) {
      setAlliance(station);

      switch (station) {
        case RED_1 -> assertEquals(Alliance.RED, container.alliance().orElseThrow());
        case BLUE_2 -> assertEquals(Alliance.BLUE, container.alliance().orElseThrow());
        default -> assertTrue(container.alliance().isEmpty());
      }

      driver.connected = false;
      tick();

      assertTrue(io.stopped);

      driver.connected = true;
      var sign = 1;

      if (station == AllianceStationID.RED_1) {
        sign = -1;
      }

      for (int angle : new int[] {0, -90, 90, 180}) {
        var heading = Rotation2d.fromDegrees(angle);
        drive.resetPose(new Pose2d(2, 3, heading));

        for (int forward : new int[] {0, 1}) {
          driver.forward = forward;
          driver.left = forward - 1;
          tick();
          var request = controls.driveRequest().velocityIn(drive.driveModel(), heading);
          var field = request.toFieldRelative(heading);
          double speed = sign * drive.driveModel().maxVelocity();

          assertEquals(driver.forward * speed, field.vx, 1e-8);
          assertEquals(driver.left * speed, field.vy, 1e-8);
          assertInstanceOf(TeleopDrive.class, owner());
        }
      }
    }
  }

  @Test
  void autonomousReservesDriveAndUtilityNeverRunsTeleopOutputs() {
    startAligned();
    driver.forward = 1;
    scheduler.cancelAll();
    setMode(RobotMode.AUTONOMOUS, true);

    assertSame(container.navigationGrid(), pathfinding.planner.map());

    var auto = container.navigator().pathfindToPose(FieldConstants.GOAL).logAs("auto", AUTONOMOUS);
    scheduler.schedule(auto);
    driver.lock = true;
    driver.reset = true;
    tick();

    assertSame(auto, owner());
    assertTrue(io.stopped);

    tick();

    assertSame(auto, owner());
    assertEquals(1, pathfinding.submitted);
    assertEquals(0, io.requestedVelocity.vx, 1e-9);

    scheduler.cancelAll();
    setMode(RobotMode.AUTONOMOUS, false);
    tick();

    assertFalse(scheduler.isRunning(auto));

    var preview = new Pose2d(5, 4, Rotation2d.ZERO);

    drive.resetPose(preview);
    auto.log.recordPreview();
    auto.log.clearPreview();
    auto.log.recordPreview();

    assertEquals(1, pathfinding.submitted);
    assertEquals(preview, poseState.getPose());

    var actual = new Pose2d(5.35, 4.35, Rotation2d.fromDegrees(10));
    drive.resetPose(actual);
    setMode(RobotMode.AUTONOMOUS, true);
    var graph = container.superstructure().buildRootGraph();
    scheduler.schedule(graph);
    scheduler.schedule(auto);
    tick();

    assertSame(auto, owner());
    assertEquals(2, pathfinding.submitted);
    assertEquals(actual.getTranslation(), pathfinding.start);
    assertEquals(actual, poseState.getPose());
    assertTrue(io.stopped);

    scheduler.cancel(auto);
    tick();

    assertTrue(io.stopped);
    assertTrue(scheduler.isRunning(graph));

    scheduler.cancel(graph);
    tick();

    assertFalse(scheduler.isRunning(graph));

    setMode(RobotMode.UTILITY, true);
    tick();

    assertTrue(io.stopped);

    setMode(RobotMode.TELEOPERATED, true);
    driver.lock = false;
    driver.reset = false;
    tick();
    tick();

    assertTrue(io.requestedVelocity.vx > 0);
  }

  @Test
  void onlyPassingTheGateSubmitsAnActionToTheRunningGraph() {
    setMode(RobotMode.AUTONOMOUS, true);
    setAlliance(AllianceStationID.BLUE_2);
    var root = container.superstructure();
    var graph = root.buildRootGraph();
    scheduler.schedule(graph);

    var gate = new Pose2d(15.2, 4, Rotation2d.ZERO);
    var points = List.of(new Point(gate, true, 2, 2, 0, null));
    var requests = new ArrayList<Action>();
    var path = container.navigator().pathfindThroughPoses(points).logAs("lift", AUTONOMOUS);
    path.onGatePassed(
        number -> {
          if (number == 1) {
            requests.add(root.request(Goal.UPPER));
          }
        });

    drive.resetPose(new Pose2d(15.2, 3.25, Rotation2d.ZERO));
    tick();
    path.log.recordPreview();
    scheduler.schedule(path);
    tick();
    scheduler.cancel(path);
    tick();

    assertTrue(requests.isEmpty());
    assertTrue(io.stopped);

    // 只替换实测位姿，过门、停车和动作请求都走生产调度器。
    scheduler.schedule(path);
    tick();
    assertTrue(scheduler.isRunning(path));

    pathfinding.offer(pathfinding.start, pathfinding.goal);

    for (int i = 0; i < 320 && scheduler.isRunning(path); i++) {
      double y = Math.min(4, 3.25 + i * .008);
      drive.resetPose(new Pose2d(15.2, y, Rotation2d.ZERO));
      tick();
    }

    tick();
    tick();

    assertTrue(path.succeeded());
    assertEquals(1, requests.size());
    assertEquals(Status.RUNNING, requests.getFirst().status());
    assertTrue(scheduler.isRunning(graph));
    assertFalse(scheduler.isRunning(path));
    assertTrue(io.stopped);
  }

  @Test
  void disabledCancelsMotorCommandButKeepsBothSensorSubsystemsRunning() {
    startDriving();
    var command = owner();
    int cameraBefore = cameraReads;
    int moduleBefore = io.reads;

    setMode(RobotMode.TELEOPERATED, false);
    tick();
    tick();

    assertFalse(scheduler.isRunning(command));
    assertTrue(io.stopped);
    assertEquals(cameraBefore + 2, cameraReads);
    assertEquals(moduleBefore + 2, io.reads);
  }

  private boolean owns(String name) {
    return owners().stream().anyMatch(c -> c.name().equals(name));
  }

  private void startAligned() {
    driver.forward = 0;
    setAlliance(AllianceStationID.BLUE_2);
    drive.resetPose(new Pose2d(3, 3, Rotation2d.ZERO));
    startDriving();
  }

  private void back(boolean pressed) {
    driver.pathfind = pressed;
    tick();
  }

  @Test
  void backRespondsToBothOverrideThresholdsWithStartHeld() {
    startAligned();
    drive.resetPose(new Pose2d(3, 3, Rotation2d.fromDegrees(40)));
    driver.reset = true;
    driver.turn = .15;
    driver.forward = .25;
    back(true);

    assertTrue(owns("PathfindToPose"));
    assertEquals(Rotation2d.ZERO, controls.driveRequest().forwardDirection());

    driver.turn = .151;
    tick();
    driver.forward = 0;
    driver.turn = 0;
    tick();

    assertInstanceOf(TeleopDrive.class, owner());

    back(false);
    assertEquals(Rotation2d.ZERO, controls.driveRequest().forwardDirection());

    back(true);
    assertTrue(owns("PathfindToPose"));

    driver.forward = .20;
    driver.left = .16;
    tick();
    driver.left = 0;
    driver.forward = 0;
    tick();

    assertInstanceOf(TeleopDrive.class, owner());
    assertEquals(2, pathfinding.submitted);
  }

  @Test
  void backConflictsSuppressAllAssistsUntilReleasedAndLockWins() {
    startAligned();
    driver.align = true;
    back(true);

    assertInstanceOf(TeleopDrive.class, owner());

    driver.align = false;
    tick();

    assertInstanceOf(TeleopDrive.class, owner());

    back(false);
    back(true);

    assertTrue(owns("PathfindToPose"));

    driver.lateral = true;
    tick();
    back(false);

    assertInstanceOf(TeleopDrive.class, owner());

    driver.lateral = false;
    tick();
    driver.heading = true;
    tick();

    assertTrue(owns("DriveWithHeading"));

    back(true);
    assertInstanceOf(TeleopDrive.class, owner());

    driver.heading = false;
    back(false);
    back(true);
    driver.lock = true;
    tick();

    assertEquals("LockWheels", owner().name());

    driver.lock = false;
    tick();

    assertInstanceOf(TeleopDrive.class, owner());
    assertEquals(2, pathfinding.submitted);
  }

  @Test
  void disconnectDisableAndModeChangesRequireAFreshBackPress() {
    startAligned();
    back(true);

    assertTrue(owns("PathfindToPose"));

    driver.connected = false;
    back(false);
    driver.connected = true;
    back(true);

    assertInstanceOf(TeleopDrive.class, owner());

    back(false);
    back(true);

    assertTrue(owns("PathfindToPose"));

    setMode(RobotMode.TELEOPERATED, false);
    tick();
    setMode(RobotMode.AUTONOMOUS, true);
    tick();

    assertFalse(owns("PathfindToPose"));

    setMode(RobotMode.TELEOPERATED, true);
    tick();
    tick();

    assertInstanceOf(TeleopDrive.class, owner());

    back(false);
    back(true);

    assertTrue(owns("PathfindToPose"));
    assertEquals(3, pathfinding.submitted);
  }

  @Test
  void pressingBackWhileMovingOrWithUnknownSideDoesNotArmALaterStart() {
    startAligned();
    io.measuredVelocity.vx = .3;
    back(true);
    io.measuredVelocity.vx = 0;
    tick();
    tick();

    assertEquals(0, pathfinding.submitted);
    assertInstanceOf(TeleopDrive.class, owner());

    back(false);
    setAlliance(AllianceStationID.UNKNOWN);
    back(true);
    setAlliance(AllianceStationID.BLUE_2);
    tick();

    assertEquals(0, pathfinding.submitted);

    back(false);
    back(true);

    assertEquals(1, pathfinding.submitted);
  }

  @Test
  void practiceAlignmentStillWorksWhenTheDeployedGridIsWrong() {
    cleanUp();
    startContainer("practice", "2024");
    assertFalse(container.navigationGrid().ready());
    startAligned();
    driver.lateral = true;
    tick();
    assertTrue(owns("DirectDriveAlongLine"));
    driver.align = true;
    tick();
    assertTrue(owns("DirectDriveToPose"));
    assertEquals(0, pathfinding.submitted);
  }

  // 与默认车用同一张 2025 地图。从驾驶站读按键，再观察真正占用手臂的命令。
  @Test
  void subzeroMapsEachButtonOnceAndKeepsTheDriverOnTheSameAnnualMap() {
    cleanUp();
    var arm = new Arm(new FakeArmIO(), ArmConfig.subzero(), RobotState::isEnabled, powerState);
    var intake =
        new Intake(new FakeIntakeIO(), IntakeConfig.subzero(), RobotState::isEnabled, powerState);
    var controls =
        ControlsAssembly.create(Constants.Mode.SIM, RobotVariant.SUBZERO, MatchState::getAlliance);
    startContainer("2025", "2025", controls, new RobotContainer.Mechanisms(arm, intake));
    setAlliance(AllianceStationID.BLUE_2);
    drive.resetPose(new Pose2d(2.25, 4.05, Rotation2d.ZERO));
    DriverStationSim.setJoystickAxesAvailable(0, 0b111111);
    DriverStationSim.setJoystickButtonsAvailable(0, 0xffffL);

    try {
      scheduler.schedule(container.superstructure().buildRootGraph());
      pressGameButtons();
      assertArmCommand(arm, "CORAL_IDLE");
      pressGameButtons(Button.FACE_LEFT);
      assertArmCommand(arm, "ALGAE_IDLE");
      pressGameButtons(Button.FACE_LEFT);
      assertArmCommand(arm, "ALGAE_IDLE");
      pressGameButtons(Button.DPAD_DOWN);
      pressGameButtons(Button.FACE_UP);
      assertArmCommand(arm, "ALGAE_PRE_GET");
      assertEquals(.56515, elevatorIO.targetMeters, 1e-6);
      pressGameButtons();
      pressGameButtons(Button.BACK, Button.START);
      assertArmCommand(arm, "SIDE_CHANGE");
      assertEquals(0, pathfinding.submitted);
      assertTrue(owners().stream().anyMatch(TeleopDrive.class::isInstance));
    } finally {
      DriverStationSim.setJoystickButtonsAvailable(0, 0);
      DriverStationSim.setJoystickAxesAvailable(0, 0);
      DriverStationSim.notifyNewData();
      DriverStationBackend.refreshData();
    }
  }

  private void pressGameButtons(Button... pressed) {
    for (var button : Button.values()) {
      DriverStationSim.setJoystickButton(0, button.value, false);
    }
    for (var button : pressed) {
      DriverStationSim.setJoystickButton(0, button.value, true);
    }

    DriverStationSim.notifyNewData();
    DriverStationBackend.refreshData();

    for (int i = 0; i < 5; i++) {
      cycle();
    }
  }

  private void assertArmCommand(Arm arm, String state) {
    var names = scheduler.getRunningCommandsFor(arm).stream().map(Command::name).toList();
    assertEquals(List.of("Superstructure/" + state), names);
  }

  @Test
  void annualMapIgnoresBothAlignmentButtonsDuringHeadingAndBack() {
    cleanUp();
    startContainer("2025", "2025");
    startAligned();
    drive.resetPose(new Pose2d(2.25, 4.05, Rotation2d.ZERO));
    driver.lateral = true;
    driver.align = true;
    driver.heading = true;
    tick();
    assertTrue(owns("DriveWithHeading"));
    driver.heading = false;
    tick();
    back(true);
    assertTrue(owns("PathfindToPose"));
    assertEquals(1, pathfinding.submitted);
  }

  @Test
  void lineWaitsForReleaseOnUnknownAllianceAndFollowsTheRedAxisOnNextPress() {
    driver.forward = 0;
    drive.resetPose(new Pose2d(13.518, 5.043, Rotation2d.PI));
    startDriving();
    driver.lateral = true;
    tick();
    setAlliance(AllianceStationID.RED_1);
    driver.forward = .5;
    tick();
    assertTrue(io.stopped);
    assertFalse(owns("DirectDriveAlongLine"));

    driver.lateral = false;
    tick();
    driver.lateral = true;
    tick();
    assertTrue(owns("DirectDriveAlongLine"));

    for (int i = 0; i < 30; i++) {
      tick();
    }

    assertTrue(io.requestedVelocity.vx > .5);
    assertEquals(0, io.requestedVelocity.vy, .01);
    assertEquals(0, io.requestedVelocity.omega, .01);
  }

  @Test
  void assistPriorityAndSuppressionSurviveConflictingButtons() {
    startAligned();
    driver.heading = true;
    driver.lateral = true;
    driver.align = true;
    tick();

    assertTrue(owns("DirectDriveToPose"));

    driver.align = false;
    tick();

    assertInstanceOf(TeleopDrive.class, owner());

    driver.lateral = false;
    driver.heading = false;
    tick();
    driver.heading = true;
    driver.lateral = true;
    tick();

    assertTrue(owns("DirectDriveAlongLine"));

    driver.lock = true;
    tick();

    assertEquals("LockWheels", owner().name());

    driver.lock = false;
    tick();

    assertInstanceOf(TeleopDrive.class, owner());
  }

  @Test
  void reconnectDisableAndOverrideNeedFreshPress() {
    startAligned();
    driver.lateral = true;
    tick();

    assertTrue(owns("DirectDriveAlongLine"));

    driver.connected = false;
    tick();
    driver.connected = true;
    tick();

    assertInstanceOf(TeleopDrive.class, owner());

    driver.lateral = false;
    tick();
    driver.lateral = true;
    tick();

    assertTrue(owns("DirectDriveAlongLine"));

    setMode(RobotMode.TELEOPERATED, false);
    tick();
    setMode(RobotMode.TELEOPERATED, true);
    tick();

    assertInstanceOf(TeleopDrive.class, owner());

    driver.lateral = false;
    tick();
    driver.lateral = true;
    tick();
    driver.left = .5;
    tick();
    driver.left = 0;
    tick();
    tick();

    assertInstanceOf(TeleopDrive.class, owner());

    driver.align = true;
    tick();

    assertInstanceOf(TeleopDrive.class, owner());
  }

  @Test
  void stalePoseReleasesLeaseAndDoesNotRestartWhileHeld() {
    startAligned();
    driver.lateral = true;
    tick();

    assertTrue(owns("DirectDriveAlongLine"));
    assertEquals("assist-lateral", container.lights().winner("left"));

    io.timestampOffset = -.4;

    for (int i = 0; i < 17; i++) {
      tick();
    }

    assertFalse(owns("DirectDriveAlongLine"));
    assertNotEquals("assist-lateral", container.lights().winner("left"));

    io.timestampOffset = 0;
    tick();

    assertInstanceOf(TeleopDrive.class, owner());
  }

  @Test
  void higherPriorityCanTakeOverButReleaseDoesNotFallBack() {
    startAligned();
    driver.heading = true;
    tick();

    assertTrue(owns("DriveWithHeading"));

    driver.lateral = true;
    tick();

    assertTrue(owns("DirectDriveAlongLine"));

    driver.align = true;
    tick();

    assertTrue(owns("DirectDriveToPose"));

    driver.align = false;
    tick();

    assertInstanceOf(TeleopDrive.class, owner());
    assertNotEquals("assist-pose", container.lights().winner("left"));
  }
}
