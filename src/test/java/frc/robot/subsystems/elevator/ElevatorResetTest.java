// 验证电梯的堵转复位经过真实 IO 和 CTRE 官方设备仿真：从带零位偏置的位置开始，下到底部判定顶住并清零。
// 先在独立电梯上验证故障和限流，再用相同的两台模拟控制器驱动整车的两级滑轨。
package frc.robot.subsystems.elevator;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.junit.jupiter.api.Assertions.fail;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.Utils;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.sim.ChassisReference;
import com.ctre.phoenix6.sim.TalonFXSimState;
import com.ctre.phoenix6.unmanaged.Unmanaged;
import combata.installation.MotorWiring;
import ctre.PhoenixElevator;
import frc.robot.lib.hardware.ctre.TalonFXLimitWriter;
import java.util.List;
import java.util.OptionalDouble;
import java.util.concurrent.locks.LockSupport;
import org.frcsim.physics.MujocoWorld;
import org.frcsim.physics.MujocoWorld.Pose;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Tag;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.ValueSource;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.driverstation.internal.DriverStationBackend;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.math.system.DCMotor;
import org.wpilib.simulation.BatterySim;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.ElevatorSim;
import org.wpilib.simulation.RoboRioSim;
import org.wpilib.simulation.SimHooks;
import org.wpilib.system.RobotController;
import subzero.ElevatorModel;
import subzero.SubzeroModelTest;

class ElevatorResetTest {
  private static final double LOOP_SECONDS = 0.01;

  // 上电时转子传感器的零位未知：读数比真实位置高这么多。
  private static final double SENSOR_OFFSET_METERS = 0.3;

  // 没有行程限位的模型用这个范围，电梯可以一直往下走。
  private static final double UNBOUNDED_METERS = 100.0;

  private ElevatorConfig config;
  private ElevatorIOPhoenix io;
  private ElevatorIO.ElevatorIOInputs inputs;
  private TalonFXSimState leaderSim;
  private TalonFXSimState followerSim;

  private final TalonFXLimitWriter writer = new TalonFXLimitWriter();

  @BeforeAll
  static void initializeHal() {
    assertTrue(HAL.initialize());

    // 未调用 TimedRobot.startCompetition() 时框架不公开机器人模式，这里显式通知初始化结束。
    DriverStationBackend.observeUserProgramStarting();
  }

  @BeforeEach
  void setUp() {
    SimHooks.pauseTiming();
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setRobotMode(RobotMode.TELEOPERATED);
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();
    config = ElevatorConfig.combatA();
    inputs = new ElevatorIO.ElevatorIOInputs();
  }

  // 每个用例只装配一对控制器，避免在同一总线上关掉后立即重新配置相同的 ID。
  private void setUpExternalModel() {
    io = new ElevatorIOPhoenix(config, writer);
    leaderSim = io.leader.getSimState();
    leaderSim.Orientation = ChassisReference.Clockwise_Positive;
    followerSim = io.follower.getSimState();
    followerSim.Orientation = ChassisReference.CounterClockwise_Positive;
    leaderSim.setMotorType(TalonFXSimState.MotorType.KrakenX60);
    followerSim.setMotorType(TalonFXSimState.MotorType.KrakenX60);
    // 等首个固件版本帧就绪，避免首拍开环请求早于桌面设备上线。
    assertTrue(io.leader.getVersion().waitForUpdate(.5).getStatus().isOK());
  }

  @AfterEach
  void tearDown() {
    Scheduler.getDefault().cancelAll();
    Unmanaged.feedEnable(0);
    DriverStationSim.setEnabled(false);
    DriverStationSim.notifyNewData();
    DriverStationSim.setDsAttached(false);
    writer.close();

    if (io != null) {
      io.close();
    }

    SimHooks.resumeTiming();
  }

  /** 行程两端有硬限位的电梯模型，从 startMeters 开始。 */
  private ElevatorSim limitedModel(double startMeters) {
    return new ElevatorSim(
        DCMotor.getKrakenX60Foc(config.motorCount()),
        config.gearing(),
        config.carriageMassKg(),
        config.spoolRadiusMeters(),
        config.minMeters(),
        config.maxMeters(),
        config.gravity(),
        startMeters);
  }

  /** 没有硬限位的电梯模型：电梯一直下不到底，用来验证复位超时。 */
  private ElevatorSim unboundedModel() {
    return new ElevatorSim(
        DCMotor.getKrakenX60Foc(config.motorCount()),
        config.gearing(),
        config.carriageMassKg(),
        config.spoolRadiusMeters(),
        -UNBOUNDED_METERS,
        UNBOUNDED_METERS,
        config.gravity(),
        0.0);
  }

  /** 一个周期：读控制器的输出电压，推进机构模型，把带零位偏置的读数回填给设备，再读输入。 */
  private void step(ElevatorSim model) {
    Unmanaged.feedEnable(1);
    SimHooks.stepTiming(LOOP_SECONDS);
    double supplyVolts = RobotController.getBatteryVoltage();
    leaderSim.setSupplyVoltage(supplyVolts);
    followerSim.setSupplyVoltage(supplyVolts);

    double combinedVolts = (leaderSim.getMotorVoltage() + followerSim.getMotorVoltage()) / 2;
    model.setInputVoltage(combinedVolts);
    model.update(LOOP_SECONDS);

    double readingMeters = model.getPosition() + SENSOR_OFFSET_METERS;
    double rotorRotations = readingMeters / config.metersPerMechRotation() * config.gearing();
    double rotorRps = model.getVelocity() / config.metersPerMechRotation() * config.gearing();

    leaderSim.setRawRotorPosition(rotorRotations);
    leaderSim.setRotorVelocity(rotorRps);
    followerSim.setRawRotorPosition(rotorRotations);
    followerSim.setRotorVelocity(rotorRps);

    // CTRE 的状态帧按真实时间推进，避免仿真时钟跑完去抖窗口时仍在读同一帧。
    LockSupport.parkNanos((long) (LOOP_SECONDS * 1e9));
    io.updateInputs(inputs);
  }

  /** 每个周期推进复位，直到复位完成或用完 seconds；返回是否复位完成。 */
  private boolean resetFor(ElevatorSim model, double seconds) {
    int cycles = (int) (seconds / LOOP_SECONDS);

    for (int i = 0; i < cycles && !inputs.initialized; i++) {
      io.reset();
      step(model);
    }

    return inputs.initialized;
  }

  @Test
  void bothControllersDriveNestedSlides() {
    var sim = new ElevatorIOSim(config, writer);
    io = sim;
    // 同一 JVM 中 Phoenix 会保留上一用例写过的用户零点。先对齐空夹具的原始转子和用户零点，
    // 再由生产 Lift 写入有偏置的初始位置。此后只允许 LimitReset 写零。
    var rotor = sim.ports().leader();
    assertTrue(rotor.setRotorVelocity(0).isOK());
    assertTrue(rotor.setRawRotorPosition(0).isOK());
    LockSupport.parkNanos(25_000_000L);
    assertTrue(sim.setPosition(0));
    try (var world = new MujocoWorld(.001)) {
      var car = world.car("lift", SubzeroModelTest.liftRig(.6), new Pose(0, 0, 0));
      var lift = new MotorWiring.Lift(sim.ports(), car);
      var stage = car.axis(ElevatorModel.STAGE);
      var carriage = car.axis(ElevatorModel.CARRIAGE);
      boolean descending = false;
      boolean pushing = false;
      double previous = .6;
      int settled = 0;
      for (int batch = 0; batch < 1300; batch++) {
        Unmanaged.feedEnable(1);
        SimHooks.stepTiming(.005);
        if (batch >= 20 && batch % 2 == 0) {
          if (!inputs.initialized) {
            io.reset();
          } else {
            io.setPositionMeters(1.10);
          }
        }
        lift.readOutputs(12);
        for (int i = 0; i < 5; i++) {
          world.step();
        }
        lift.writeSensors(.005);
        LockSupport.parkNanos(5_000_000L);
        if (batch % 2 == 0) {
          io.updateInputs(inputs);
        }
        double h = stage.read().position() + carriage.read().position();
        assertEquals(previous, h, .025);
        previous = h;
        assertEquals(stage.read().position(), carriage.read().position(), .003);
        if (batch == 18) {
          assertEquals(h + .30, inputs.positionMeters, .025);
        }
        if (!inputs.initialized
            && h < .3
            && inputs.appliedVolts < -1
            && inputs.followerVolts < -1) {
          descending = true;
        }
        if (h < .001
            && stage.read().effort() < -700
            && inputs.statorCurrentAmps > 45
            && inputs.followerStatorCurrentAmps > 45) {
          pushing = true;
        }
        if (inputs.initialized
            && Math.abs(h - 1.1) < config.toleranceMeters()
            && Math.abs(inputs.velocityMps) < .05) {
          settled++;
        } else {
          settled = 0;
        }
        if (settled >= 40) {
          break;
        }
        assertFalse(inputs.resetTimedOut);
      }
      assertTrue(descending);
      assertTrue(pushing, "触底时两台电机均须提供向下的推力");
      assertTrue(inputs.initialized);
      assertEquals(1.10, previous, config.toleranceMeters());
      assertEquals(previous, inputs.positionMeters, .005);
      assertTrue(settled >= 40);
      assertTrue(inputs.followerStatorCurrentAmps > 1);
    }
  }

  @Test
  void resetsFromMidTravelWithUnknownSensorZero() {
    setUpExternalModel();
    ElevatorSim model = limitedModel(0.6);

    assertTrue(resetFor(model, 3.0), "从行程中部 3 秒内复位完成");

    // 复位前读数带着零位偏置；复位把底部记为行程下限后，读数和物理位置一致。
    step(model);

    assertEquals(config.minMeters(), model.getPosition(), 1e-9);
    assertEquals(config.minMeters(), inputs.positionMeters, 1e-3);
  }

  private void awaitLimits(ElevatorSim model, OptionalDouble cap, double expected) {
    for (int i = 0; i < 100; i++) {
      io.setSupplyLimits(cap);
      step(model);

      if (inputs.limitConfirmedAmps[0] == expected && inputs.limitConfirmedAmps[1] == expected) {
        return;
      }
    }

    fail(String.join(", ", inputs.limitStatus));
  }

  @Test
  void supplyLimitPreservesStatorAndRestoresBothMotors() {
    setUpExternalModel();
    var model = limitedModel(0.6);

    assertTrue(resetFor(model, 3.0));

    awaitLimits(model, OptionalDouble.of(14), 14);

    for (int i = 0; i < 2; i++) {
      assertTrue(inputs.supplyValid[i], inputs.supplyStatus[i]);
      assertEquals(14, inputs.limitConfirmedAmps[i], inputs.limitStatus[i]);
    }

    for (var motor : List.of(io.leader, io.follower)) {
      var group = new CurrentLimitsConfigs();

      assertTrue(motor.getConfigurator().refresh(group).isOK());
      assertEquals(14, group.SupplyCurrentLimit);
      assertEquals(config.statorCurrentLimitAmps(), group.StatorCurrentLimit);
    }

    awaitLimits(model, OptionalDouble.empty(), config.supplyCurrentLimitAmps());

    for (int i = 0; i < 2; i++) {
      assertEquals(
          config.supplyCurrentLimitAmps(), inputs.limitConfirmedAmps[i], inputs.limitStatus[i]);
    }
  }

  @Tag("mechanism")
  @Test
  void resetsFromTopOfTravel() {
    setUpExternalModel();
    ElevatorSim model = limitedModel(config.maxMeters());

    assertTrue(resetFor(model, 5.0), "从行程顶端 5 秒内复位完成");
  }

  @Test
  void resetsWhenAlreadyAtBottom() {
    setUpExternalModel();
    ElevatorSim model = limitedModel(config.minMeters());

    assertTrue(resetFor(model, 0.5), "已在底部时 0.5 秒内复位完成");
  }

  @Test
  void bothSimulatedControllersSeeTheSharedBattery() {
    // 此用例观察实时设备状态帧，无需冻结 HAL 时钟。
    SimHooks.resumeTiming();
    double original = RoboRioSim.getVInVoltage();

    try {
      var sim = new ElevatorIOSim(config, writer);
      io = sim;
      var lift = MotorWiring.elevator(sim.ports(), config);

      // 沿用设备的状态帧频率；本用例只验证共享供电，不额外配置 CAN。
      var leaderVoltage = io.leader.getSupplyVoltage(false);
      var followerVoltage = io.follower.getSupplyVoltage(false);

      verifySharedSupplyVoltage(lift, leaderVoltage, followerVoltage, 0, "空载基线");
      verifySharedSupplyVoltage(lift, leaderVoltage, followerVoltage, 150, "负载压降");
      verifySharedSupplyVoltage(lift, leaderVoltage, followerVoltage, 0, "空载恢复");
    } finally {
      RoboRioSim.setVInVoltage(original);
      SimHooks.pauseTiming();
    }
  }

  private void verifySharedSupplyVoltage(
      PhoenixElevator lift,
      BaseStatusSignal leaderVoltage,
      BaseStatusSignal followerVoltage,
      double loadAmps,
      String stage) {
    BaseStatusSignal.refreshAll(leaderVoltage, followerVoltage);
    double leaderFrameBefore = supplyFrameTime(leaderVoltage);
    double followerFrameBefore = supplyFrameTime(followerVoltage);

    double expectedVolts = BatterySim.calculateDefaultBatteryLoadedVoltage(loadAmps);
    RoboRioSim.setVInVoltage(expectedVolts);
    double deliveredVolts = RobotController.getBatteryVoltage();

    assertEquals(expectedVolts, deliveredVolts, 1e-5, stage + " HAL 供电");

    lift.readOutputs(deliveredVolts);
    double writtenAt = Utils.getCurrentTimeSeconds();
    long startedAt = System.nanoTime();

    io.updateInputs(inputs);

    // CTRE 帧时间与宿主等待期限使用不同的时钟；这里只等读回，不补写供电或推进机构。
    long deadline = startedAt + 1_000_000_000L;
    boolean bothCorrect = false;

    while (System.nanoTime() < deadline) {
      BaseStatusSignal.refreshAll(leaderVoltage, followerVoltage);

      if (supplyMatchesAfter(leaderVoltage, expectedVolts, Math.max(leaderFrameBefore, writtenAt))
          && supplyMatchesAfter(
              followerVoltage, expectedVolts, Math.max(followerFrameBefore, writtenAt))
          && System.nanoTime() <= deadline) {
        bothCorrect = true;
        break;
      }

      LockSupport.parkNanos(5_000_000L);
    }

    String evidence =
        String.format(
            "%s：负载 %.0f A，期望 %.3f V，HAL %.3f V，等待 %.2f ms，CTRE 写入 %.6f s，当前 %.6f s%n%s%n%s",
            stage,
            loadAmps,
            expectedVolts,
            deliveredVolts,
            (System.nanoTime() - startedAt) / 1e6,
            writtenAt,
            Utils.getCurrentTimeSeconds(),
            supplyEvidence(io.leader.getDeviceID(), leaderVoltage, leaderFrameBefore),
            supplyEvidence(io.follower.getDeviceID(), followerVoltage, followerFrameBefore));
    System.out.println(evidence);

    assertTrue(bothCorrect, evidence);
  }

  private static double supplyFrameTime(BaseStatusSignal signal) {
    var timestamp = signal.getAllTimestamps().getSystemTimestamp();

    if (!timestamp.isValid()) {
      return Double.NEGATIVE_INFINITY;
    }

    return timestamp.getTime();
  }

  private static boolean supplyMatchesAfter(
      BaseStatusSignal signal, double expectedVolts, double afterSeconds) {
    return signal.getStatus().isOK()
        && supplyFrameTime(signal) > afterSeconds
        && Math.abs(signal.getValueAsDouble() - expectedVolts) <= .05;
  }

  private static String supplyEvidence(int motorId, BaseStatusSignal signal, double previousFrame) {
    var timestamp = signal.getAllTimestamps().getSystemTimestamp();
    return String.format(
        "电机 %d，%.3f V，%.1f Hz，%s，帧 %.6f s，前帧 %.6f s，有效 %b",
        motorId,
        signal.getValueAsDouble(),
        signal.getAppliedUpdateFrequency(),
        signal.getStatus(),
        timestamp.getTime(),
        previousFrame,
        timestamp.isValid());
  }

  @Test
  void positionControlWorksAfterReset() throws InterruptedException {
    var sim = new ElevatorIOSim(config, writer);
    io = sim;
    var lift = MotorWiring.elevator(sim.ports(), config);
    var elevator = new Elevator(io, config, () -> true);
    double upperMeters = 1.10;
    Command moveTo = elevator.moveTo(upperMeters);

    // 电梯去上位：命令先完成上电复位（电梯从行程中部下到底部），再移动到上位并稳定。
    readWithTiming(elevator, lift);
    Scheduler.getDefault().schedule(moveTo);
    int cycles = (int) (11.0 / LOOP_SECONDS);

    for (int i = 0; i < cycles && Scheduler.getDefault().isScheduledOrRunning(moveTo); i++) {
      readWithTiming(elevator, lift);
      Scheduler.getDefault().run();

      assertFalse(elevator.inFault(), () -> "电梯报告故障 " + elevator.faultReason());

      // CTRE 的设备仿真按真实时间运行：每个周期也等够一个控制周期的真实时间，
      // 电梯在仿真时间里才按真实速度移动，运动超时的判定才和实车一致。
      Thread.sleep((long) (LOOP_SECONDS * 1000));
    }

    assertFalse(Scheduler.getDefault().isRunning(moveTo), "复位加移动在 11 秒内到位");
    assertTrue(elevator.motionComplete(), "命令正常到位后结束");
    assertEquals(upperMeters, elevator.positionMeters(), config.toleranceMeters());
  }

  @Test
  void resetTimesOutWhenBottomIsNeverReached() {
    setUpExternalModel();
    ElevatorSim model = unboundedModel();
    int cycles = (int) ((config.limitReset().timeoutSeconds() + 1.0) / LOOP_SECONDS);

    for (int i = 0; i < cycles; i++) {
      io.reset();
      step(model);
    }

    assertTrue(inputs.resetTimedOut, "下不到底，复位超时");
    assertFalse(inputs.initialized, "超时时没有复位");
  }

  @Test
  void stoppingOutputRestartsTheTimeoutClock() {
    setUpExternalModel();
    ElevatorSim model = unboundedModel();
    double secondsBeforeStop = 3.0;
    double secondsAfterStop = config.limitReset().timeoutSeconds() - 0.5;

    // 复位进行 3 秒后停止输出，再继续复位不到 5 秒：从重新开始算起没有超时。
    runReset(model, secondsBeforeStop);
    io.setStop();
    runReset(model, secondsAfterStop);

    assertFalse(inputs.resetTimedOut, "停止输出后超时重新计时");

    // 继续到重新开始后明显超过 5 秒：报超时。
    runReset(model, 2.5);
    assertTrue(inputs.resetTimedOut, "重新开始后超过时限");
  }

  private void runReset(ElevatorSim model, double seconds) {
    int cycles = (int) (seconds / LOOP_SECONDS);

    for (int i = 0; i < cycles; i++) {
      io.reset();
      step(model);
    }
  }

  // 读输入需要推进仿真时间：ElevatorIOSim 每次读输入推进一个控制周期。
  private void readWithTiming(Elevator elevator, PhoenixElevator lift) {
    Unmanaged.feedEnable(1);
    lift.readOutputs(RobotController.getBatteryVoltage());
    lift.advance(LOOP_SECONDS);
    SimHooks.stepTiming(LOOP_SECONDS);
    elevator.readInputs();
  }

  @ParameterizedTest
  @ValueSource(booleans = {true, false})
  void eitherMotorAloneDrivesTheSameSlideInBothDirections(boolean leader) {
    var sim = new ElevatorIOSim(config, writer);
    io = sim;
    try (var world = new MujocoWorld(.001)) {
      var car = world.car("lift", SubzeroModelTest.liftRig(.6), new Pose(0, 0, 0));
      var lift = new MotorWiring.Lift(sim.ports(), car);
      var active = io.leader;
      var disconnected = io.follower;
      if (!leader) {
        active = io.follower;
        disconnected = io.leader;
      }
      // 固定转子的力矩夹具。断开一侧的输出，检查另一侧对主动轴的正反向力。
      assertTrue(active.getVersion().waitForUpdate(.5).getStatus().isOK());
      assertTrue(disconnected.getVersion().getStatus().isOK());
      assertTrue(disconnected.setControl(new NeutralOut()).isOK());
      for (int direction : new int[] {-1, 1}) {
        double volts = direction * 1.5;
        Unmanaged.feedEnable(.5);
        assertTrue(active.setControl(new VoltageOut(volts).withEnableFOC(true)).isOK());
        for (int n = 0; n < 32; n++) {
          lift.readOutputs(12);
          world.step();
          SimHooks.stepTiming(.005);
          LockSupport.parkNanos(5_000_000L);
        }
        io.updateInputs(inputs);
        double effort = car.axis(ElevatorModel.STAGE).read().effort();
        System.out.printf(
            "leader %b direction %d effort %.1f N currents %.1f / %.1f A%n",
            leader, direction, effort, inputs.statorCurrentAmps, inputs.followerStatorCurrentAmps);
        assertTrue(direction * effort > 300);
        if (leader) {
          assertTrue(inputs.statorCurrentAmps > 40);
          assertEquals(0, inputs.followerStatorCurrentAmps, 1);
        } else {
          assertTrue(inputs.followerStatorCurrentAmps > 40);
          assertEquals(0, inputs.statorCurrentAmps, 1);
        }
      }
    }
  }
}
