// 单一 5 ms 设备时钟，每批读取一次实际输出，在一个 MuJoCo 世界内推进全部车辆。
// 主线程只接收已经完成的批次。时间不足保留余数，超过追赶上限或队列容量要记明细。
package frc.sim.combata;

import frc.sim.combata.Actuators.Mechanisms;
import frc.sim.combata.Actuators.Rollers;
import frc.sim.combata.impact.ImpactCar;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import org.frcsim.physics.MujocoWorld;
import org.frcsim.physics.MujocoWorld.Contact;
import org.frcsim.physics.StepClock;
import org.frcsim.physics.SwerveChassis;
import org.frcsim.physics.SwerveChassis.Input;
import org.frcsim.physics.SwerveChassis.State;
import org.frcsim.wpilib.phoenix.PhoenixSwerve;
import org.wpilib.system.Notifier;
import org.wpilib.system.Timer;

final class PhysicsLoop implements AutoCloseable {
  static final double STEP = .001;
  static final double PERIOD = .005;
  private static final int QUEUE_LIMIT = 500;
  private final StepClock clock = new StepClock(STEP, 20);
  private final MujocoWorld world;
  private final SwerveChassis car;
  private final ImpactCar impactCar;
  private final PhoenixSwerve drive;
  private final Mechanisms mechanisms;
  private final VehiclePower power;
  private final Notifier notifier;
  private volatile boolean enabled;
  private volatile boolean closed;
  private volatile Throwable failure;
  private double previous;
  private final Object lock = new Object();
  private List<Sample> samples = new ArrayList<>();
  private List<VehiclePower.Frame> loads = new ArrayList<>();
  private List<Double> batchMs = new ArrayList<>();
  private List<Double> solveMs = new ArrayList<>();
  private List<Double> nativeMs = new ArrayList<>();
  private int overflow;
  private Batch last;
  private final double[] peaks = new double[4];

  record Sample(double time, State car, List<Contact> contacts, ImpactCar.Frame impact) {
    String firstFault() {
      if (!car.spatial().firstFault().isEmpty()) return "Robot " + car.spatial().firstFault();
      if (impact != null && !impact.car().spatial().firstFault().isEmpty())
        return "ImpactCar " + impact.car().spatial().firstFault();
      return "";
    }
  }

  record Batch(
      Sample last,
      VehiclePower.Frame power,
      List<Input> torques,
      Rollers rollers,
      double timestamp,
      double lag,
      double dropped) {}

  record Snapshot(
      Batch current,
      List<Sample> steps,
      List<VehiclePower.Frame> power,
      int overflow,
      double[] timingMs,
      List<Double> solveMs,
      List<Double> nativeMs,
      List<Double> batchMs) {}

  PhysicsLoop(
      MujocoWorld world,
      SwerveChassis car,
      ImpactCar impactCar,
      PhoenixSwerve drive,
      Mechanisms mechanisms,
      VehiclePower power) {
    this.world = world;
    this.car = car;
    this.impactCar = impactCar;
    this.drive = drive;
    this.mechanisms = mechanisms;
    this.power = power;
    var torques = drive.readOutputs(power.volts());
    mechanisms.readOutputs(power.volts());
    drive.writeSensors(car.state(), PERIOD);
    var initial = new Sample(world.time(), car.state(), List.of(), null);
    last =
        new Batch(
            initial,
            power.sample(),
            torques,
            new Rollers(0, 0, 0),
            Timer.getMonotonicTimestamp(),
            0,
            0);
    notifier = new Notifier(this::tick);
    notifier.setName("Robot physics");
  }

  void start() {
    previous = Timer.getMonotonicTimestamp();
    notifier.startPeriodic(PERIOD);
  }

  private void tick() {
    if (closed || failure != null) return;
    try {
      double now = Timer.getMonotonicTimestamp();
      double elapsed = now - previous;
      previous = now;
      int count = clock.advance(elapsed);
      if (count > 0) advance(now, elapsed, count);
    } catch (RuntimeException | Error error) {
      // 报错和停止由主线程处理。回调内不能关闭并等待自己。
      failure = error;
    }
  }

  private void advance(double now, double elapsed, int count) {
    long start = System.nanoTime();
    double volts = power.volts();
    var torques = drive.readOutputs(volts);
    mechanisms.readOutputs(volts);
    car.drive(torques);
    long read = System.nanoTime();
    long initial = world.nativeNanos();
    boolean active = enabled;
    var steps = new ArrayList<Sample>(count);
    for (int i = 0; i < count; i++) {
      if (impactCar != null) impactCar.apply(world.time(), active, STEP);
      var contacts = world.step();
      ImpactCar.Frame other = null;
      if (impactCar != null) other = impactCar.afterStep();
      steps.add(new Sample(world.time(), car.state(), contacts, other));
    }
    long solved = System.nanoTime();
    drive.writeSensors(car.state(), count * STEP);
    var rollers = mechanisms.writeSensors(count * STEP);
    var supply = power.sample();
    var batch =
        new Batch(
            steps.getLast(),
            supply,
            torques,
            rollers,
            now,
            clock.pendingSeconds(),
            clock.droppedSeconds());
    long written = System.nanoTime();
    synchronized (lock) {
      if (samples.size() + count > QUEUE_LIMIT) {
        overflow += samples.size();
        samples.clear();
        loads.clear();
        solveMs.clear();
        nativeMs.clear();
        batchMs.clear();
      }
      samples.addAll(steps);
      loads.add(supply);
      last = batch;
      double solve = (solved - read) / 1e6;
      solveMs.add(solve);
      batchMs.add((written - start) / 1e6);
      nativeMs.add((world.nativeNanos() - initial) / 1e6);
      peaks[0] = Math.max(peaks[0], elapsed * 1000);
      peaks[1] = Math.max(peaks[1], (read - start) / 1e6);
      peaks[2] = Math.max(peaks[2], solve);
      peaks[3] = Math.max(peaks[3], (written - solved) / 1e6);
    }
  }

  Snapshot capture(boolean active) {
    if (failure != null) throw new IllegalStateException("物理线程已停止", failure);
    enabled = active;
    synchronized (lock) {
      var result =
          new Snapshot(last, samples, loads, overflow, peaks.clone(), solveMs, nativeMs, batchMs);
      samples = new ArrayList<>();
      loads = new ArrayList<>();
      solveMs = new ArrayList<>();
      nativeMs = new ArrayList<>();
      batchMs = new ArrayList<>();
      Arrays.fill(peaks, 0);
      return result;
    }
  }

  @Override
  public void close() {
    closed = true;
    notifier.stop();
    notifier.close();
  }
}
