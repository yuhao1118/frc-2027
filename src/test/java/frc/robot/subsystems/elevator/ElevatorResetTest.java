// 验证电梯的堵转复位经过真实 IO 和 CTRE 官方设备仿真：从带零位偏置的位置开始，下到底部判定顶住并清零。
// 前三个用例由测试自己推进机构模型并回填设备仿真，初始高度和有没有行程限位由用例决定；
// 位置控制的用例走 ElevatorIOSim 的完整链路。
package frc.robot.subsystems.elevator;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.sim.ChassisReference;
import com.ctre.phoenix6.sim.TalonFXSimState;
import com.ctre.phoenix6.unmanaged.Unmanaged;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.driverstation.internal.DriverStationBackend;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.math.system.DCMotor;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.ElevatorSim;
import org.wpilib.simulation.SimHooks;
import org.wpilib.system.RobotController;
import org.wpilib.system.Timer;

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
    io = new ElevatorIOPhoenix(config);
    inputs = new ElevatorIO.ElevatorIOInputs();
    leaderSim = io.leader.getSimState();
    leaderSim.Orientation = ChassisReference.Clockwise_Positive;
    followerSim = io.follower.getSimState();
    followerSim.Orientation = ChassisReference.CounterClockwise_Positive;
    leaderSim.setMotorType(TalonFXSimState.MotorType.KrakenX60);
    followerSim.setMotorType(TalonFXSimState.MotorType.KrakenX60);
  }

  @AfterEach
  void tearDown() {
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
  void resetsFromMidTravelWithUnknownSensorZero() {
    ElevatorSim model = limitedModel(0.6);

    assertTrue(resetFor(model, 3.0), "从行程中部 3 秒内复位完成");

    // 复位前读数带着零位偏置；复位把底部记为行程下限后，读数和物理位置一致。
    step(model);
    assertEquals(config.minMeters(), model.getPosition(), 1e-9);
    assertEquals(config.minMeters(), inputs.positionMeters, 1e-3);
  }

  @Test
  void resetsFromTopOfTravel() {
    ElevatorSim model = limitedModel(config.maxMeters());
    assertTrue(resetFor(model, 5.0), "从行程顶端 5 秒内复位完成");
  }

  @Test
  void resetsWhenAlreadyAtBottom() {
    ElevatorSim model = limitedModel(config.minMeters());
    assertTrue(resetFor(model, 0.5), "已在底部时 0.5 秒内复位完成");
  }

  @Test
  void positionControlWorksAfterReset() {
    var simIO = new ElevatorIOSim(config);
    var elevator = new Elevator(simIO, config, Timer::getTimestamp, () -> true);
    double upperMeters = 1.10;

    // 使能后先复位：电梯从行程中部下到底部。
    runUntilInitialized(elevator, 3.0);
    assertTrue(elevator.isInitialized(), "3 秒内复位完成");

    // 复位后位置控制的读数正确：电梯到达上位。
    int cycles = (int) (8.0 / LOOP_SECONDS);
    for (int i = 0; i < cycles; i++) {
      elevator.resetPosition();
      elevator.applyGoal(upperMeters);
      readWithTiming(elevator);
    }
    assertEquals(upperMeters, elevator.positionMeters(), config.toleranceMeters());
  }

  @Test
  void resetTimesOutWhenBottomIsNeverReached() {
    ElevatorSim model = unboundedModel();
    int cycles = (int) ((config.calibrationTimeoutSeconds() + 1.0) / LOOP_SECONDS);
    for (int i = 0; i < cycles; i++) {
      io.reset();
      step(model);
    }

    assertTrue(inputs.resetTimedOut, "下不到底，复位超时");
    assertFalse(inputs.initialized, "超时时没有复位");
  }

  @Test
  void stoppingOutputRestartsTheTimeoutClock() {
    ElevatorSim model = unboundedModel();
    double secondsBeforeStop = 3.0;
    double secondsAfterStop = config.calibrationTimeoutSeconds() - 0.5;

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

  private void runUntilInitialized(Elevator elevator, double seconds) {
    int cycles = (int) (seconds / LOOP_SECONDS);
    for (int i = 0; i < cycles && !elevator.isInitialized(); i++) {
      elevator.resetPosition();
      readWithTiming(elevator);
    }
  }

  // 读输入需要推进仿真时间：ElevatorIOSim 每次读输入推进一个控制周期。
  private void readWithTiming(Elevator elevator) {
    Unmanaged.feedEnable(1);
    SimHooks.stepTiming(LOOP_SECONDS);
    elevator.readInputs();
  }
}
