// 用桌面 Phoenix 设备验证仿真装配、摆放、转舵和行驶，物理由 DriveIOSim 的 Notifier 推进。
// 核对两车供电档位，并在仿真设备上检查配置切换与恢复。
package frc.robot.subsystems.drive;

import static org.junit.jupiter.api.Assertions.*;

import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.unmanaged.Unmanaged;
import frc.robot.generated.TunerConstants6766;
import frc.robot.lib.hardware.ctre.TalonFXLimitWriter;
import frc.robot.robotstate.PoseState;
import frc.robot.sim.ArenaModel;
import frc.robot.sim.Chassis;
import frc.robot.subsystems.power.PowerProfile;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import org.frcsim.Arena;
import org.frcsim.wpilib.PhoenixSwerve;
import org.frcsim.wpilib.PhoenixSwerve.Mount;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.ValueSource;
import org.wpilib.driverstation.internal.DriverStationBackend;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.math.system.DCMotor;
import org.wpilib.simulation.BatterySim;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.RoboRioSim;
import org.wpilib.system.Timer;

class DriveIOSimTest {
  private static List<ModuleSettings> originalSettings;
  private final TalonFXLimitWriter writer = new TalonFXLimitWriter();

  @AfterEach
  void closeWriter() {
    writer.close();
  }

  @BeforeAll
  static void hal() {
    assertTrue(HAL.initialize());
    DriverStationBackend.observeUserProgramStarting();
    // 在本组第一次装配前取值，避免后执行的用例读到已被改写的配置。
    originalSettings = hardwareSettings();
  }

  // 独立测试没有机器人主循环。显式启动模拟驾驶站，避免设备收到目标却保持零电压。
  @BeforeEach
  void startDriverStation() {
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setRobotMode(RobotMode.TELEOPERATED);
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();
  }

  @AfterEach
  void stopDriverStation() {
    Unmanaged.feedEnable(0);
    DriverStationSim.setEnabled(false);
    DriverStationSim.notifyNewData();
    // 新数据包会重新标记驾驶站已连接，最后再断开。
    DriverStationSim.setDsAttached(false);
  }

  // 等到最新样本离当前时刻 50 ms 以内：仿真里程计在程序启动后可能短暂中断，固定等待不够。
  private static void awaitFreshSamples(DriveIOSim io, DriveIO.DriveIOInputs inputs) {
    double deadline = Timer.getMonotonicTimestamp() + 2.0;
    double age = Double.POSITIVE_INFINITY;
    do {
      Unmanaged.feedEnable(0.5);
      Timer.delay(0.01);
      io.updateInputs(inputs);
      int n = inputs.sampleTimestamps.length;
      if (n > 0) {
        age = Timer.getMonotonicTimestamp() - inputs.sampleTimestamps[n - 1];
      }
    } while (age > 0.05 && Timer.getMonotonicTimestamp() < deadline);
  }

  // 50 Hz 供电与轮速各自更新。必须在同一份输入里读到有效的八路供电和已跟上的四轮。
  private static void awaitWheelSpeeds(
      DriveIOSim io, DriveIO.DriveIOInputs inputs, double min, double max, double timeoutSeconds) {
    double deadline = Timer.getMonotonicTimestamp() + timeoutSeconds;
    do {
      Unmanaged.feedEnable(0.5);
      Timer.delay(0.005);
      io.updateInputs(inputs);
    } while ((!allWheelsWithin(inputs, min, max) || !allSuppliesValid(inputs))
        && Timer.getMonotonicTimestamp() < deadline);
    for (int i = 0; i < 8; i++) {
      assertTrue(
          inputs.supplyValid[i],
          "供电 " + i + " " + inputs.supplyStatus[i] + "，读数年龄 " + inputs.supplyAgeSeconds[i]);
      assertTrue(Double.isFinite(inputs.supplyCurrentAmps[i]));
    }
  }

  private static boolean allSuppliesValid(DriveIO.DriveIOInputs inputs) {
    for (boolean valid : inputs.supplyValid) {
      if (!valid) return false;
    }
    return true;
  }

  private static boolean allWheelsWithin(DriveIO.DriveIOInputs inputs, double min, double max) {
    if (inputs.moduleVelocities.length < 4) {
      return false;
    }
    for (var module : inputs.moduleVelocities) {
      double forward = module.velocity * module.angle.getCos();
      if (forward < min
          || forward > max
          || Math.abs(module.velocity * module.angle.getSin()) > 0.2) {
        return false;
      }
    }
    return true;
  }

  @Test
  void simulationLeavesHardwareSettingsUntouched() {
    var combatA = DriveConfig.combatA();
    var combatB = DriveConfig.combatB();
    assertNotEquals(0.0, combatA.drive().couplingRatio());
    try (var io = new DriveIOSim(combatA, Pose2d.ZERO, writer)) {
      awaitFreshSamples(io, new DriveIO.DriveIOInputs());
      assertEquals(originalSettings, hardwareSettings());
    }
    assertEquals(originalSettings, hardwareSettings());
    assertEquals(combatA, DriveConfig.combatA());
    assertEquals(combatB, DriveConfig.combatB());
  }

  // 原生模块装配时会写入初始设备配置，比较数值快照才能发现浅拷贝。
  private record ModuleSettings(
      double coupling, double statorLimit, int remoteSensorId, double magnetOffset) {}

  private static List<ModuleSettings> hardwareSettings() {
    return List.of(
            TunerConstants6766.FrontLeft,
            TunerConstants6766.FrontRight,
            TunerConstants6766.BackLeft,
            TunerConstants6766.BackRight)
        .stream()
        .map(
            module ->
                new ModuleSettings(
                    module.CouplingGearRatio,
                    module.DriveMotorInitialConfigs.CurrentLimits.StatorCurrentLimit,
                    module.SteerMotorInitialConfigs.Feedback.FeedbackRemoteSensorID,
                    module.EncoderInitialConfigs.MagnetSensor.MagnetOffset))
        .toList();
  }

  private DriveIOSim open(Pose2d initial, boolean arena) {
    var config = DriveConfig.combatA();
    if (!arena) return new DriveIOSim(config, initial, writer);
    var factory =
        ArenaModel.factory(new Arena(ArenaModel.STEP), Chassis.of(config, "nominal"), initial);
    return new DriveIOSim(config, initial, writer, factory);
  }

  @ParameterizedTest
  @ValueSource(booleans = {false, true})
  void steeringAtZeroWheelSpeedKeepsChassisStill(boolean arena) {
    try (var io = open(Pose2d.ZERO, arena)) {
      var inputs = new DriveIO.DriveIOInputs();
      awaitFreshSamples(io, inputs);
      steerAtRest(io, inputs, 0, 0);
      steerAtRest(io, inputs, 60, 60);
      steerAtRest(io, inputs, 0, 0);
      steerAtRest(io, inputs, 60, -60);
      steerAtRest(io, inputs, 0, 0);
    }
  }

  private static void steerAtRest(
      DriveIOSim io, DriveIO.DriveIOInputs inputs, double leftDegrees, double rightDegrees) {
    var start = io.modelPose();
    var initial = inputs.moduleVelocities;
    assertEquals(4, initial.length);
    double[] degrees = {leftDegrees, rightDegrees, leftDegrees, rightDegrees};
    double deadline = Timer.getMonotonicTimestamp() + 3;
    double maxDistance = 0;
    double maxYaw = 0;
    double maxSpeed = 0;
    double maxOmega = 0;
    for (int step = 1; ; step++) {
      Unmanaged.feedEnable(0.5);
      var targets = steerTargets(initial, degrees, step);
      io.setModuleTargets(targets, new double[4], new double[4]);
      Timer.delay(0.01);
      io.updateInputs(inputs);

      // 转舵和回正时的偏移可能相互抵消，逐帧取峰值。
      var pose = io.modelPose();
      maxDistance =
          Math.max(maxDistance, pose.getTranslation().getDistance(start.getTranslation()));
      maxYaw =
          Math.max(maxYaw, Math.abs(pose.getRotation().minus(start.getRotation()).getDegrees()));
      for (var velocity : List.of(io.modelVelocity(), inputs.velocity)) {
        maxSpeed = Math.max(maxSpeed, Math.hypot(velocity.vx, velocity.vy));
        maxOmega = Math.max(maxOmega, Math.abs(velocity.omega));
      }
      assertTrue(
          Timer.getMonotonicTimestamp() < deadline,
          () ->
              String.format(
                  "转舵超时，目标 %.0f°/%.0f°，实测 %s，电压 %s V，运行许可 %b，连接 %b，设备重启 %b，样本数 %d",
                  leftDegrees,
                  rightDegrees,
                  Arrays.toString(inputs.moduleVelocities),
                  Arrays.toString(inputs.steerVolts),
                  Unmanaged.getEnableState(),
                  inputs.connected,
                  inputs.deviceReset,
                  inputs.sampleTimestamps.length));
      // 前 10 帧转到目标，再观察至少 15 帧，确保真实舵角已跟上。
      if (step >= 25 && atSteerTargets(inputs, targets)) break;
    }
    String peaks =
        String.format(
            "转舵 %.0f°/%.0f°，峰值 %.5f m，%.4f°，%.4f m/s，%.4f rad/s",
            leftDegrees, rightDegrees, maxDistance, maxYaw, maxSpeed, maxOmega);
    System.out.println(peaks);
    assertTrue(
        maxDistance <= 0.001 && maxYaw <= 0.2 && maxSpeed <= 0.01 && maxOmega <= 0.02, peaks);
  }

  private static SwerveModuleVelocity[] steerTargets(
      SwerveModuleVelocity[] initial, double[] degrees, int step) {
    var targets = new SwerveModuleVelocity[4];
    double progress = Math.min(1, step / 10.0);
    for (int i = 0; i < targets.length; i++) {
      var angle = initial[i].angle.interpolate(Rotation2d.fromDegrees(degrees[i]), progress);
      targets[i] = new SwerveModuleVelocity(0, angle);
    }
    return targets;
  }

  private static boolean atSteerTargets(
      DriveIO.DriveIOInputs inputs, SwerveModuleVelocity[] targets) {
    if (!inputs.connected || inputs.deviceReset || inputs.sampleTimestamps.length == 0)
      return false;
    for (int i = 0; i < targets.length; i++) {
      // 零轮速下检查轮面方向。Phoenix 可以选择相差 180° 的等效目标。
      var measured = inputs.moduleVelocities[i].angle;
      var error = measured.minus(targets[i].optimize(measured).angle);
      if (!Double.isFinite(error.getDegrees()) || Math.abs(error.getDegrees()) > 2) return false;
    }
    return true;
  }

  @Test
  void resetPoseMovesModelAndKeepsGyroReading() {
    var io =
        new DriveIOSim(DriveConfig.combatA(), new Pose2d(2, 2, Rotation2d.fromDegrees(90)), writer);
    var inputs = new DriveIO.DriveIOInputs();
    try {
      awaitFreshSamples(io, inputs);

      // 非零初始摆放（2,2,90°）在推进后保持（无目标→无运动）。
      assertEquals(2, io.modelPose().getX(), 0.001);
      assertEquals(2, io.modelPose().getY(), 0.001);
      assertEquals(Math.PI / 2, io.modelPose().getRotation().getRadians(), 0.001);
      double headingBeforeReset = inputs.rawHeading.getRadians();
      assertEquals(Math.PI / 2, headingBeforeReset, Math.toRadians(2));

      // resetPose 把模型摆到目标位姿；陀螺仪读数不随模型跳变。
      var target = new Pose2d(4, 3, Rotation2d.ZERO);
      io.resetPose(target);
      Unmanaged.feedEnable(1);
      Timer.delay(0.05);
      io.updateInputs(inputs);
      assertEquals(4, io.modelPose().getX(), 0.001);
      assertEquals(3, io.modelPose().getY(), 0.001);
      assertEquals(0, io.modelPose().getRotation().getRadians(), 0.001);
      assertEquals(headingBeforeReset, inputs.rawHeading.getRadians(), Math.toRadians(2));

      // Phoenix 原生估计器自己的 resetPose 只重置它的估计，不移动模型。
      io.drivetrain.resetPose(Pose2d.ZERO);
      Unmanaged.feedEnable(1);
      Timer.delay(0.05);
      io.updateInputs(inputs);
      assertEquals(4, io.modelPose().getX(), 0.001);
      assertEquals(3, io.modelPose().getY(), 0.001);
      assertEquals(0, io.modelPose().getRotation().getRadians(), 0.001);
    } finally {
      io.close();
    }
  }

  @Test
  void resetPoseKeepsEstimateHeadingAtTarget() {
    var io =
        new DriveIOSim(DriveConfig.combatA(), new Pose2d(2, 2, Rotation2d.fromDegrees(90)), writer);
    var poseState = new PoseState(Timer::getTimestamp);
    try (var drive =
        new Drive(io, DriveConfig.combatA(), () -> false, Timer::getTimestamp, poseState)) {
      Unmanaged.feedEnable(1);
      Timer.delay(0.1);
      drive.readInputs();

      // 陀螺仪读数停在 90°：重置后估计航向以目标位姿为准，读数没有被当成一次转向。
      drive.resetPose(new Pose2d(4, 3, Rotation2d.ZERO));
      awaitFreshSamples(io, new DriveIO.DriveIOInputs());
      drive.readInputs();
      drive.publishState();
      assertEquals(4, poseState.getPose().getX(), 0.01);
      assertEquals(3, poseState.getPose().getY(), 0.01);
      assertEquals(0, poseState.getPose().getRotation().getRadians(), Math.toRadians(2));
    }
  }

  @Test
  void bothRobotsKeepDriveLimitsMonotonicAsProtectionIncreases() {
    for (var config : new DriveConfig[] {DriveConfig.combatA(), DriveConfig.combatB()}) {
      assertTrue(config.driveLimit(PowerProfile.NORMAL).isEmpty());
      assertEquals(40, config.driveLimit(PowerProfile.ELEVATOR_UP).orElseThrow());
      assertEquals(40, config.driveLimit(PowerProfile.CONSERVE).orElseThrow());
      assertEquals(30, config.driveLimit(PowerProfile.CRITICAL).orElseThrow());
      assertTrue(config.steerLimit(PowerProfile.NORMAL).isEmpty());
      assertTrue(config.steerLimit(PowerProfile.ELEVATOR_UP).isEmpty());
      assertEquals(8, config.steerLimit(PowerProfile.CONSERVE).orElseThrow());
      assertEquals(6, config.steerLimit(PowerProfile.CRITICAL).orElseThrow());
    }
  }

  // 保持周期读写，观察切档到最后一台确认的延迟，避免在测试中直接操作写入线程。
  private static void awaitLimits(
      DriveIOSim io,
      DriveIO.DriveIOInputs inputs,
      DriveConfig config,
      PowerProfile profile,
      int driveChanges,
      int steerChanges) {
    var drive = config.driveLimit(profile);
    var steer = config.steerLimit(profile);
    double start = Timer.getMonotonicTimestamp();
    double maxReadMs = 0;
    double maxSubmitMs = 0;
    long[] previousGeneration = inputs.limitGeneration.clone();
    double[] confirmedAtMs = new double[8];
    do {
      Unmanaged.feedEnable(0.5);
      double submit = Timer.getMonotonicTimestamp();
      io.setSupplyLimits(drive, steer);
      maxSubmitMs = Math.max(maxSubmitMs, (Timer.getMonotonicTimestamp() - submit) * 1000);
      Timer.delay(.010);
      double before = Timer.getMonotonicTimestamp();
      io.updateInputs(inputs);
      maxReadMs = Math.max(maxReadMs, (Timer.getMonotonicTimestamp() - before) * 1000);
      boolean confirmed = true;
      for (int i = 0; i < 8; i++) {
        int changes = driveChanges;
        if (i >= 4) changes = steerChanges;
        if (inputs.limitGeneration[i] != changes
            || inputs.limitConfirmedAmps[i] != inputs.limitTargetAmps[i]) {
          confirmed = false;
        } else if (changes != previousGeneration[i] && confirmedAtMs[i] == 0) {
          confirmedAtMs[i] = (Timer.getMonotonicTimestamp() - start) * 1000;
        }
      }
      if (confirmed) {
        assertTrue(inputs.odometryValid);
        // 限流回执和 100 Hz 采样分属两个线程。四档都在原预算内等到回执和新样本。
        if (inputs.sampleTimestamps.length == 0) continue;
        System.out.printf(
            "Drive profile %s, all confirmed in %.2f ms, max input %.2f ms, max submit %.2f ms, confirmations %s ms, last writes %s ms%n",
            profile,
            (Timer.getMonotonicTimestamp() - start) * 1000,
            maxReadMs,
            maxSubmitMs,
            Arrays.toString(confirmedAtMs),
            Arrays.toString(inputs.limitDurationMs));
        return;
      }
    } while (Timer.getMonotonicTimestamp() - start < 2);
    fail(
        "未同时取得限流回执与里程计，样本数 "
            + inputs.sampleTimestamps.length
            + "，状态 "
            + Arrays.toString(inputs.limitStatus));
  }

  // 配置回读和异步限流确认是独立的 CAN 传输。只补读丢包，不重发写入，不重试值不符。
  private static CurrentLimitsConfigs readLimits(TalonFX motor) {
    var group = new CurrentLimitsConfigs();
    var reader = motor.getConfigurator();
    var status = reader.refresh(group, .1);
    for (int retry = 0;
        retry < 2 && (status == StatusCode.RxTimeout || status == StatusCode.TxFailed);
        retry++) {
      Timer.delay(.020);
      status = reader.refresh(group, .1);
    }
    assertTrue(status.isOK(), "电流限制回读失败 " + status);
    return group;
  }

  @Test
  void asynchronousSupplyProfilesPreserveSlipCurrentAndSteering() {
    var inputs = new DriveIO.DriveIOInputs();
    var config = DriveConfig.combatA();
    try (var io = new DriveIOSim(config, Pose2d.ZERO, writer);
        var activeWriter = writer) {
      awaitFreshSamples(io, inputs);
      var motor = io.drivetrain.getModule(0).getDriveMotor();
      var baseline = readLimits(motor);
      awaitLimits(io, inputs, config, PowerProfile.ELEVATOR_UP, 1, 0);
      for (int i = 0; i < 4; i++) {
        assertEquals(40, inputs.limitConfirmedAmps[i], inputs.limitStatus[i]);
        assertEquals(0, inputs.limitGeneration[i + 4]);
      }
      // 节电收紧转向，行走维持上行时的 40 A，目标代次不变。
      awaitLimits(io, inputs, config, PowerProfile.CONSERVE, 1, 1);
      for (int i = 0; i < 4; i++) {
        assertEquals(40, inputs.limitConfirmedAmps[i]);
        assertEquals(8, inputs.limitConfirmedAmps[i + 4]);
      }
      var actual = readLimits(motor);
      assertEquals(baseline.StatorCurrentLimit, actual.StatorCurrentLimit);
      assertEquals(40, actual.SupplyCurrentLimit);
      awaitLimits(io, inputs, config, PowerProfile.CRITICAL, 2, 2);
      for (int i = 0; i < 4; i++) {
        assertEquals(30, inputs.limitConfirmedAmps[i], inputs.limitStatus[i]);
        assertEquals(6, inputs.limitConfirmedAmps[i + 4], inputs.limitStatus[i + 4]);
      }
      actual = readLimits(motor);
      assertEquals(30, actual.SupplyCurrentLimit);
      assertEquals(baseline.StatorCurrentLimit, actual.StatorCurrentLimit);
      assertEquals(baseline.SupplyCurrentLowerLimit, actual.SupplyCurrentLowerLimit);
      assertEquals(baseline.SupplyCurrentLowerTime, actual.SupplyCurrentLowerTime);
      awaitLimits(io, inputs, config, PowerProfile.NORMAL, 3, 3);
      actual = readLimits(motor);
      assertEquals(baseline.SupplyCurrentLimit, actual.SupplyCurrentLimit);
      assertEquals(baseline.StatorCurrentLimit, actual.StatorCurrentLimit);
      assertEquals(baseline.SupplyCurrentLowerTime, actual.SupplyCurrentLowerTime);
      assertTrue(inputs.sampleTimestamps.length > 0);
    } finally {
      Unmanaged.feedEnable(0);
    }
  }

  @Test
  void simulatedSupplyLimitsTopSpeedButStillTracksLowSpeed() {
    double original = RoboRioSim.getVInVoltage();
    try (var io = open(Pose2d.ZERO, true)) {
      var inputs = new DriveIO.DriveIOInputs();
      awaitFreshSamples(io, inputs);
      for (int i = 0; i < 4; i++) {
        var module = io.drivetrain.getModule(i);
        for (var motor : List.of(module.getDriveMotor(), module.getSteerMotor())) {
          assertTrue(motor.getSupplyVoltage().setUpdateFrequency(100).isOK());
        }
      }
      double loaded = topSpeed(io, inputs, 150);
      double unloaded = topSpeed(io, inputs, 0);
      System.out.printf("实测模拟车速 9 V %.3f / 12 V %.3f m/s%n", loaded, unloaded);
      assertTrue(loaded > 2 && loaded < unloaded - .4);
    } finally {
      RoboRioSim.setVInVoltage(original);
    }
  }

  private static double topSpeed(DriveIOSim io, DriveIO.DriveIOInputs inputs, double amps) {
    double expected = BatterySim.calculateDefaultBatteryLoadedVoltage(amps);
    RoboRioSim.setVInVoltage(expected);
    var targets = new SwerveModuleVelocity[4];
    Arrays.setAll(targets, i -> new SwerveModuleVelocity(1, Rotation2d.ZERO));
    io.setModuleTargets(targets, new double[4], new double[4]);
    awaitWheelSpeeds(io, inputs, .8, 1.2, 3);
    assertTrue(allWheelsWithin(inputs, .8, 1.2), Arrays.toString(inputs.moduleVelocities));

    Arrays.setAll(targets, i -> new SwerveModuleVelocity(5.21, Rotation2d.ZERO));
    io.setModuleTargets(targets, new double[4], new double[4]);
    // 以车身速度的稳定窗口比较电压影响，不能只看空转轮速。
    double last = Double.NaN;
    double stableSince = Timer.getMonotonicTimestamp();
    double start = stableSince;
    while (true) {
      Unmanaged.feedEnable(.5);
      Timer.delay(.01);
      io.updateInputs(inputs);
      double now = Timer.getMonotonicTimestamp();
      double speed = io.modelVelocity().vx;
      if (!Double.isFinite(last) || Math.abs(speed - last) > .05 || speed < 2) {
        last = speed;
        stableSince = now;
      }
      assertTrue(now - start < 4, "车速未稳定 " + speed);
      if (now - stableSince > .25) break;
    }
    for (int i = 0; i < 4; i++) {
      var module = io.drivetrain.getModule(i);
      for (var motor : List.of(module.getDriveMotor(), module.getSteerMotor())) {
        var signal = motor.getSupplyVoltage().refresh();
        assertTrue(signal.getStatus().isOK(), signal.getStatus().toString());
        assertEquals(expected, signal.getValueAsDouble(), .05);
      }
    }
    return io.modelVelocity().vx;
  }

  @Test
  void desktopResetKeepsBodyAndIncomingImages() {
    var start = new Pose2d(2, 2, Rotation2d.fromDegrees(90));
    try (var io = open(start, true)) {
      var inputs = new DriveIO.DriveIOInputs();
      awaitFreshSamples(io, inputs);
      io.resetPose(Pose2d.ZERO);
      awaitFreshSamples(io, inputs);
      assertEquals(0, io.placements());
      assertEquals(2, io.modelPose().getX(), .001);
      assertEquals(2, io.modelPose().getY(), .001);
      assertEquals(90, io.modelPose().getRotation().getDegrees(), .1);
      assertEquals(90, inputs.rawHeading.getDegrees(), 2);
    }
  }

  @Test
  void backwardMechanicalInstallationCannotHideBehindMotorFeedback() {
    var config = DriveConfig.combatA();
    var spec = Chassis.of(config, "nominal");
    // 架空四轮，排除另外三轮拖着反装轮走的情况。关掉 Notifier 再比较累计轴角。
    var arena = new Arena(ArenaModel.STEP, (x, y) -> 0);
    var car = arena.car("wrong-mount", spec, new Arena.Pose(0, 0, 0));
    DriveIOSim.Factory factory =
        (pigeon, constants, devices) -> {
          var mounts = new ArrayList<>(Arrays.stream(constants).map(Mount::nominal).toList());
          var fl = mounts.getFirst();
          mounts.set(
              0,
              new Mount(
                  !fl.driveClockwise(),
                  fl.steerClockwise(),
                  fl.encoderClockwise(),
                  fl.encoderOffsetTurns()));
          var bridge =
              new PhoenixSwerve(
                  car,
                  pigeon,
                  constants,
                  devices,
                  mounts,
                  DCMotor.getKrakenX60Foc(1),
                  DCMotor.getKrakenX60Foc(1));
          return new ArenaModel(arena, car, spec, bridge);
        };
    double[] travel = new double[4];
    try (var io = new DriveIOSim(config, Pose2d.ZERO, writer, factory)) {
      var inputs = new DriveIO.DriveIOInputs();
      awaitFreshSamples(io, inputs);
      var targets = new SwerveModuleVelocity[4];
      Arrays.setAll(targets, i -> new SwerveModuleVelocity(1, Rotation2d.ZERO));
      io.setModuleTargets(targets, new double[4], new double[4]);
      for (int i = 0; i < 50; i++) {
        Unmanaged.feedEnable(.5);
        Timer.delay(.01);
        io.updateInputs(inputs);
      }
      System.out.println(
          "反装 FL，轮速 " + Arrays.toString(inputs.moduleVelocities) + " 真值 " + io.modelPose());
      Arrays.setAll(travel, i -> inputs.modulePositions[i].distance);
    }
    for (int i = 0; i < 4; i++) {
      double actual = car.state().wheels().get(i).radians() * spec.wheelRadius();
      System.out.printf("轮 %d 估计 %.3f m 实际 %.3f m%n", i, travel[i], actual);
      assertTrue(travel[i] > .2);
      if (i == 0) assertEquals(-travel[i], actual, .08);
      else assertEquals(travel[i], actual, .08);
    }
  }

  @ParameterizedTest
  @ValueSource(booleans = {false, true})
  void nativeAdvanceAndModuleTargetsProduceTracking(boolean arena) {
    var io = open(new Pose2d(2, 2, Rotation2d.fromDegrees(90)), arena);
    var inputs = new DriveIO.DriveIOInputs();
    try {
      awaitFreshSamples(io, inputs);

      // 查询原生设备的 Pro 许可状态。
      assertTrue(
          io.drivetrain.getModule(0).getDriveMotor().getIsProLicensed().getValue(),
          "Drive motor should be Pro licensed");

      // 模块闭环输出类型为 Voltage。
      assertEquals(
          "Voltage",
          io.drivetrain.getModule(0).getDriveClosedLoopOutputType().toString(),
          "Drive closed loop output type should be Voltage");

      // 有效 sample-major 数组：n 样本 × 4 模块 × 9 信号时间戳。
      int n = inputs.sampleTimestamps.length;
      assertTrue(n > 0);
      assertEquals(n * 4, inputs.sampleDistancesMeters.length);
      assertEquals(n * 4, inputs.sampleAnglesRadians.length);
      assertEquals(n * 9, inputs.sampleSignalTimestamps.length);

      // 采样时间严格递增。
      for (int i = 1; i < n; i++) {
        assertTrue(inputs.sampleTimestamps[i] > inputs.sampleTimestamps[i - 1]);
      }

      // 最新 sample 时间戳与单调时钟相差 < 0.05s，覆盖时钟偏移修正。
      double latest = inputs.sampleTimestamps[n - 1];
      assertTrue(
          Math.abs(latest - Timer.getMonotonicTimestamp()) < 0.05,
          "Latest sample timestamp " + latest + " should be within 0.05s of monotonic clock");

      // 发送前进目标（1 m/s，四轮朝前）。ModuleRequest 复制四轮目标与轮力为不可变快照。
      var targets = new SwerveModuleVelocity[4];
      for (int i = 0; i < 4; i++) {
        targets[i] = new SwerveModuleVelocity(1.0, new Rotation2d());
      }
      io.setModuleTargets(targets, new double[4], new double[4]);

      // 等待物理响应：不另推进官方模型（已有 Notifier）。物理由 5 ms Notifier 推进，
      // 主机负载高时 Notifier 会被推迟，固定等待的时间可能不够；
      // 持续更新模拟设备的运行许可，直到四轮速度和电源遥测都就绪或超时。
      awaitWheelSpeeds(io, inputs, 0.80, 1.20, 3.0);

      // Voltage 闭环 + EnableFOC=true + Pro 设备：实际控制模式为 VelocityVoltageFOC。
      assertEquals(
          "VelocityVoltageFOC",
          io.drivetrain.getModule(0).getDriveMotor().getControlMode().getValue().toString(),
          "Drive motor control mode should be VelocityVoltageFOC");

      // 四轮速度跟踪 1 m/s 目标，1±0.20 m/s。
      // 用电压区分电机未启动（电压≈0）与物理已推进但未跟踪（电压正常、速度≈0）。
      assertTrue(inputs.moduleVelocities.length >= 4);
      var modelVel = io.modelVelocity();
      for (int i = 0; i < 4; i++) {
        // 轮子朝后并反转与朝前正转等效，检查车体系速度分量。
        var wheel = inputs.moduleVelocities[i];
        double v = wheel.velocity * wheel.angle.getCos();
        assertEquals(0, wheel.velocity * wheel.angle.getSin(), 0.20);
        assertTrue(
            v >= 0.80 && v <= 1.20,
            "Wheel "
                + i
                + " velocity "
                + v
                + " should be within 1±0.20 m/s"
                + " | driveVolts="
                + inputs.driveVolts[i]
                + " driveCurrentAmps="
                + inputs.driveCurrentAmps[i]
                + " modelVx="
                + modelVel.vx
                + " modelVy="
                + modelVel.vy
                + " batteryVolts="
                + inputs.batteryVolts);
      }
      assertEquals(1, modelVel.vx, .25);
      assertEquals(0, modelVel.vy, .1);
      assertTrue(io.modelPose().getY() > 2);
    } finally {
      io.close();
    }
  }
}
