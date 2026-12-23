// 主线程把一批完整的设备和接触快照送入 AdvantageKit。关闭查看工具不影响世界推进。
// 目标、估计与真值独立发布，模拟环境不订阅读取端的融合或控制结果。
package frc.sim.combata;

import frc.sim.combata.PhysicsLoop.Sample;
import frc.sim.combata.PhysicsLoop.Snapshot;
import java.util.function.ToDoubleFunction;
import org.frcsim.course.ArenaLayout;
import org.frcsim.physics.ChassisSpec;
import org.frcsim.physics.MujocoWorld;
import org.frcsim.physics.MujocoWorld.Contact;
import org.frcsim.physics.MujocoWorld.Phase;
import org.frcsim.physics.SwerveChassis.Input;
import org.frcsim.physics.SwerveChassis.State;
import org.frcsim.physics.SwerveChassis.WheelState;
import org.littletonrobotics.junction.Logger;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.system.Timer;

final class WorldLog {
  private final ChassisSpec chassis;
  private final ChassisLog chassisLog;
  private int hitCount;
  private double lastContact = -1;
  private Pose3d[] contactMarker = {};

  WorldLog(ChassisSpec chassis, boolean detail) {
    this.chassis = chassis;
    chassisLog = new ChassisLog(chassis, detail);
  }

  static void start(WorldOptions options, ChassisSpec spec) {
    String key = "Simulation/Run/";
    Logger.recordOutput(key + "Engine", "MuJoCo");
    Logger.recordOutput(key + "Version", MujocoWorld.version());
    Logger.recordOutput(key + "StepSeconds", PhysicsLoop.STEP);
    Logger.recordOutput(key + "DevicePeriod", PhysicsLoop.PERIOD);
    Logger.recordOutput(key + "Vehicle", options.variant().id());
    Logger.recordOutput(key + "World", options.world());
    Logger.recordOutput(key + "Start", options.initialPose());
    Logger.recordOutput(key + "Input", options.input());
    Logger.recordOutput(key + "Exercise", options.exercise().name());
    Logger.recordOutput(key + "Seed", options.seed());
    Logger.recordOutput(key + "Battery", options.battery());
    Logger.recordOutput(key + "Condition", options.condition());
    Logger.recordOutput(key + "WheelGrip", options.tires().grip());
    Logger.recordOutput(key + "WheelWearMm", options.tires().wearMm());
    Logger.recordOutput(key + "FrameClearanceMm", options.frameClearanceMm());
    Logger.recordOutput(key + "SteerInertia", spec.steerInertia());
    Logger.recordOutput(key + "SteerDragNm", spec.steerDragNm());
    Logger.recordOutput(key + "Tire", spec.tire().toString());
    String basis = "MK5n 角板与梁几何估计";
    if (spec.structure() != null) basis = "6766 轮位及梁板、分段护垫、1778 估计上装";
    Logger.recordOutput(key + "ModelRevision", 1);
    Logger.recordOutput(key + "Underbody", basis);
    System.out.println(
        "MuJoCo " + MujocoWorld.version() + " / " + options.variant().id() + " / " + options);
  }

  void record(Snapshot snapshot, Pose3d pose) {
    var batch = snapshot.current();
    var current = batch.last();
    var samples = snapshot.steps();
    var timings = snapshot.timingMs();
    Logger.recordOutput("Simulation/GroundTruth", pose.toPose2d());
    Logger.recordOutput("Simulation/GroundTruth3d", pose);
    Logger.recordOutput("Simulation/TrueVelocity", velocity(current.car()));
    Logger.recordOutput("Simulation/Physics/DeviceTime", batch.timestamp());
    Logger.recordOutput(
        "Simulation/Physics/AgeSeconds", Timer.getMonotonicTimestamp() - batch.timestamp());
    Logger.recordOutput(
        "Simulation/Physics/SolveMs",
        snapshot.solveMs().stream().mapToDouble(Double::doubleValue).toArray());
    Logger.recordOutput(
        "Simulation/Physics/DriveTorqueNm",
        batch.torques().stream().mapToDouble(Input::driveNm).toArray());
    Logger.recordOutput(
        "Simulation/Physics/SteerTorqueNm",
        batch.torques().stream().mapToDouble(Input::steerNm).toArray());
    wheels(current, "Azimuth", WheelState::azimuth);
    wheels(current, "SteerRate", WheelState::steerRate);
    chassisLog.record(current, samples);
    Logger.recordOutput(
        "Simulation/Physics/NativeMs",
        snapshot.nativeMs().stream().mapToDouble(Double::doubleValue).toArray());
    Logger.recordOutput("Simulation/Physics/TimingMs", timings);
    Logger.recordOutput(
        "Simulation/Physics/BatchMs",
        snapshot.batchMs().stream().mapToDouble(Double::doubleValue).toArray());
    Logger.recordOutput(
        "Simulation/Arena/Bumper",
        ArenaLayout.outline(
            chassis.bumper().length(),
            chassis.bumper().width(),
            ChassisLog.bumperPose(current.car())));
    Logger.recordOutput("Simulation/Physics/Time", current.time());
    Logger.recordOutput("Simulation/Physics/PendingSeconds", batch.lag());
    Logger.recordOutput("Simulation/Physics/DroppedSeconds", batch.dropped());
    Logger.recordOutput("Simulation/Physics/Overflow", snapshot.overflow());
    Logger.recordOutput("Simulation/Physics/Steps", samples.size());
    Logger.recordOutput("Simulation/Physics/MassKg", chassis.massKg());
    Logger.recordOutput("Simulation/Physics/Inertia", chassis.inertia());
    Logger.recordOutput("Simulation/Physics/WheelInertia", chassis.wheelInertia());
    Logger.recordOutput("Simulation/Physics/Radius", chassis.wheelRadius());
    Logger.recordOutput("Simulation/Physics/Friction", chassis.friction());
    wheels(current, "WheelAngle", WheelState::radians);
    wheels(current, "WheelSpeed", WheelState::radiansPerSecond);
    wheels(current, "Slip", WheelState::longitudinalSlip);
    wheels(current, "LateralSlip", WheelState::lateralSlip);
    wheels(current, "NormalNewtons", WheelState::normalNewtons);
    wheels(current, "GripUsage", WheelState::utilization);
    wheels(current, "GripLimitNewtons", wheel -> wheel.gripLimit() / PhysicsLoop.STEP);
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

  private static void wheels(Sample current, String key, ToDoubleFunction<WheelState> read) {
    Logger.recordOutput(
        "Simulation/Physics/" + key, current.car().wheels().stream().mapToDouble(read).toArray());
  }

  static ChassisVelocities velocity(State state) {
    var v = state.spatial().originVelocity();
    var local = new Translation2d(v.x(), v.y()).rotateBy(new Rotation2d(-state.pose().yaw()));
    return new ChassisVelocities(local.getX(), local.getY(), state.fieldVelocity().omega());
  }
}
