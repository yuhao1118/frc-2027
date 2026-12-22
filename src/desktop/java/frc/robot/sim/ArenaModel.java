// 串接 Phoenix 输出、固定子步和传感器反馈。物理线程只写完整子步，跨线程交换短批次。
// 主线程取到同一份真值用于曝光和日志。估计重置不改变位置或在途图像。
package frc.robot.sim;

import com.ctre.phoenix6.swerve.SwerveModule;
import frc.robot.subsystems.drive.DriveIOSim;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.function.Consumer;
import java.util.function.ToDoubleFunction;
import org.frcsim.Arena;
import org.frcsim.Arena.Contact;
import org.frcsim.Arena.Phase;
import org.frcsim.Arena.Pose;
import org.frcsim.ChassisSpec;
import org.frcsim.SwerveChassis;
import org.frcsim.SwerveChassis.State;
import org.frcsim.SwerveChassis.WheelState;
import org.frcsim.physics.StepClock;
import org.frcsim.wpilib.PhoenixSwerve;
import org.frcsim.wpilib.PhoenixSwerve.Mount;
import org.littletonrobotics.junction.Logger;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.system.DCMotor;

public final class ArenaModel implements DriveIOSim.Model {
  public static final double STEP = .0025;
  private static final int QUEUE_LIMIT = 200;
  private final StepClock clock = new StepClock(STEP, 8);
  private final Arena arena;
  private final Defender defender;
  private volatile boolean enabled;
  private final SwerveChassis car;
  private final PhoenixSwerve bridge;
  private final ChassisSpec chassis;
  private final ChassisLog chassisLog;
  private final Consumer<List<Sample>> observer;
  private final Object lock = new Object();
  private List<Sample> pending = new ArrayList<>();
  // 每个主周期分别保留最长的回调间隔、读设备、解物理和写设备耗时。
  private double maxGap;
  private long maxRead;
  private long maxSolve;
  private long maxWrite;
  private int overflow;
  private int hitCount;
  private double lastContact = -1;
  private Pose3d[] contactMarker = {};
  private Sample current;

  record Sample(
      double time,
      double lag,
      double dropped,
      State car,
      List<Contact> contacts,
      Defender.Frame opponent) {
    String firstFault() {
      if (!car.spatial().firstFault().isEmpty()) return "Robot " + car.spatial().firstFault();
      if (opponent != null && !opponent.car().spatial().firstFault().isEmpty())
        return "Defender " + opponent.car().spatial().firstFault();
      return "";
    }
  }

  public static DriveIOSim.Factory factory(Arena arena, ChassisSpec spec, Pose2d start) {
    return factory(arena, spec, start, samples -> {}, null, null, false);
  }

  static DriveIOSim.Factory factory(
      Arena arena,
      ChassisSpec spec,
      Pose2d start,
      Consumer<List<Sample>> observer,
      TrainingPower power,
      Defender defender,
      boolean recordSteps) {
    var car =
        arena.car(
            "Robot", spec, new Pose(start.getX(), start.getY(), start.getRotation().getRadians()));
    return (pigeon, constants, devices) -> {
      var mounts = Arrays.stream(constants).map(Mount::nominal).toList();
      var bridge =
          new PhoenixSwerve(
              car,
              pigeon,
              constants,
              devices,
              mounts,
              DCMotor.getKrakenX60Foc(1),
              DCMotor.getKrakenX60Foc(1));
      if (power != null) power.monitor(bridge);
      return new ArenaModel(arena, car, spec, bridge, observer, defender, recordSteps);
    };
  }

  public ArenaModel(Arena arena, SwerveChassis car, ChassisSpec spec, PhoenixSwerve bridge) {
    this(arena, car, spec, bridge, samples -> {}, null, false);
  }

  private ArenaModel(
      Arena arena,
      SwerveChassis car,
      ChassisSpec spec,
      PhoenixSwerve bridge,
      Consumer<List<Sample>> observer,
      Defender defender,
      boolean recordSteps) {
    this.defender = defender;
    this.observer = observer;
    this.arena = arena;
    this.car = car;
    this.chassis = spec;
    chassisLog = new ChassisLog(spec, recordSteps);
    this.bridge = bridge;
    current = new Sample(0, 0, 0, car.state(), List.of(), null);
  }

  @Override
  public void tick(double elapsed, double voltage, SwerveModule<?, ?, ?>... devices) {
    int count = clock.advance(elapsed);
    if (count == 0) return;
    long start = System.nanoTime();
    bridge.readOutputs(voltage);
    long read = System.nanoTime();
    List<Sample> batch = new ArrayList<>(count);
    for (int i = 0; i < count; i++) {
      bridge.apply(STEP);
      if (defender != null) defender.apply(arena.time(), enabled, car);
      var contacts = arena.step();
      Defender.Frame other = null;
      if (defender != null) other = defender.finish(arena.time(), contacts);
      batch.add(
          new Sample(
              arena.time(),
              clock.pendingSeconds(),
              clock.droppedSeconds(),
              car.state(),
              contacts,
              other));
    }
    long solved = System.nanoTime();
    bridge.writeSensors(batch.getLast().car(), count * STEP);
    long written = System.nanoTime();
    synchronized (lock) {
      maxGap = Math.max(maxGap, elapsed);
      maxRead = Math.max(maxRead, read - start);
      maxSolve = Math.max(maxSolve, solved - read);
      maxWrite = Math.max(maxWrite, written - solved);
      if (pending.size() + count > QUEUE_LIMIT) {
        overflow += pending.size();
        pending.clear();
      }
      pending.addAll(batch);
    }
  }

  @Override
  public void capture() {
    List<Sample> samples;
    int lost;
    double[] timings;
    synchronized (lock) {
      timings = new double[] {maxGap * 1000, maxRead / 1e6, maxSolve / 1e6, maxWrite / 1e6};
      maxGap = 0;
      maxRead = maxSolve = maxWrite = 0;
      samples = pending;
      pending = new ArrayList<>();
      lost = overflow;
    }
    if (!samples.isEmpty()) current = samples.getLast();
    if (defender != null) {
      enabled = RobotState.isEnabled();
      if (current.opponent() != null) DefenderLog.record(current.opponent(), defender.chassis());
    }
    observer.accept(samples);
    chassisLog.record(current, samples);
    Logger.recordOutput("Simulation/Physics/TimingMs", timings);
    Logger.recordOutput(
        "Simulation/Arena/Bumper",
        ArenaLayout.outline(
            chassis.length(), chassis.width(), ChassisLog.bumperPose(current.car())));
    Logger.recordOutput("Simulation/Physics/Time", current.time());
    Logger.recordOutput("Simulation/Physics/PendingSeconds", current.lag());
    Logger.recordOutput("Simulation/Physics/DroppedSeconds", current.dropped());
    Logger.recordOutput("Simulation/Physics/Overflow", lost);
    Logger.recordOutput("Simulation/Physics/Steps", samples.size());
    Logger.recordOutput("Simulation/Physics/MassKg", chassis.massKg());
    Logger.recordOutput("Simulation/Physics/Inertia", chassis.inertia());
    Logger.recordOutput("Simulation/Physics/WheelInertia", chassis.wheelInertia());
    Logger.recordOutput("Simulation/Physics/Radius", chassis.wheelRadius());
    Logger.recordOutput("Simulation/Physics/Friction", chassis.friction());
    wheels("WheelAngle", WheelState::radians);
    wheels("WheelSpeed", WheelState::radiansPerSecond);
    wheels("Slip", WheelState::longitudinalSlip);
    wheels("LateralSlip", WheelState::lateralSlip);
    wheels("NormalNewtons", WheelState::normalNewtons);
    wheels("GripUsage", WheelState::utilization);
    wheels("GripLimitNewtons", wheel -> wheel.gripLimit() / STEP);
    var contacts = samples.stream().flatMap(sample -> sample.contacts().stream()).toList();
    hitCount += (int) contacts.stream().filter(c -> c.phase() == Phase.BEGIN).count();
    Logger.recordOutput("Simulation/Arena/ContactCount", hitCount);
    // 极短的擦碰也应在实时画面里看得见，标记保留 0.3 s。原始接触仍逐步记录。
    for (var contact : contacts) {
      if (contact.phase() == Phase.END || !contact.involves("Robot")) continue;
      lastContact = contact.time();
      contactMarker =
          new Pose3d[] {
            new Pose3d(
                contact.point().x(), contact.point().y(), .43, new Rotation3d(0, Math.PI / 2, 0))
          };
    }
    if (contactMarker.length > 0 && current.time() - lastContact > .30)
      contactMarker = new Pose3d[0];
    Logger.recordOutput("Simulation/Arena/ContactMarker", contactMarker);
    Logger.recordOutput(
        "Simulation/Arena/ContactTime", contacts.stream().mapToDouble(Contact::time).toArray());
    Logger.recordOutput(
        "Simulation/Arena/ContactImpulse",
        contacts.stream().mapToDouble(Contact::normalImpulse).toArray());
    Logger.recordOutput(
        "Simulation/Arena/ContactPair",
        contacts.stream().map(c -> c.first() + "/" + c.second()).toArray(String[]::new));
    Logger.recordOutput(
        "Simulation/Arena/ContactPhase",
        contacts.stream().map(c -> c.phase().name()).toArray(String[]::new));
    Logger.recordOutput(
        "Simulation/Arena/ContactPoint",
        contacts.stream()
            .map(c -> new Translation2d(c.point().x(), c.point().y()))
            .toArray(Translation2d[]::new));
  }

  private void wheels(String key, ToDoubleFunction<WheelState> read) {
    Logger.recordOutput(
        "Simulation/Physics/" + key, current.car().wheels().stream().mapToDouble(read).toArray());
  }

  @Override
  public Pose2d modelPose() {
    return modelPose3d().toPose2d();
  }

  @Override
  public Pose3d modelPose3d() {
    return ChassisLog.pose(current.car());
  }

  @Override
  public ChassisVelocities modelVelocity() {
    var state = current.car();
    var v = state.spatial().originVelocity();
    var local = new Translation2d(v.x(), v.y()).rotateBy(new Rotation2d(-state.pose().yaw()));
    return new ChassisVelocities(local.getX(), local.getY(), state.fieldVelocity().omega());
  }
}
