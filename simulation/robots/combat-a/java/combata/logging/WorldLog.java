// 主线程把一批完整的设备和接触快照送入 AdvantageKit。关闭查看工具不影响世界推进。
// 目标、估计与真值独立发布，模拟环境不订阅读取端的融合或控制结果。
package combata.logging;

import combata.world.PhysicsLoop;
import combata.world.PhysicsLoop.Sample;
import combata.world.PhysicsLoop.Snapshot;
import combata.world.WorldAssembly;
import combata.world.WorldOptions;
import combata.world.WorldOptions.Exercise;
import java.util.List;
import org.frcsim.physics.MujocoWorld;
import org.frcsim.physics.MujocoWorld.Contact;
import org.frcsim.physics.MujocoWorld.Phase;
import org.frcsim.swerve.ChassisSpec;
import org.littletonrobotics.junction.Logger;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.system.Timer;

public final class WorldLog {
  private final ChassisLog chassisLog;
  private final ChassisSpec impactSpec;
  private int hitCount;
  private double lastContact = -1;
  private Pose3d[] contactMarker = {};

  public WorldLog(WorldOptions options, WorldAssembly scene) {
    var spec = scene.spec();
    chassisLog = new ChassisLog(spec, options.exercise() == Exercise.RAMP);
    impactSpec = scene.impactSpec();
    FieldLog.record(scene.layout(), scene.field());

    String key = "Simulation/Run/";
    Logger.recordOutput(key + "Engine", "MuJoCo");
    Logger.recordOutput(key + "Version", MujocoWorld.version());
    Logger.recordOutput(key + "StepSeconds", PhysicsLoop.STEP);
    Logger.recordOutput(key + "DevicePeriod", PhysicsLoop.PERIOD);

    Logger.recordOutput(key + "Vehicle", "combat-a");
    Logger.recordOutput(key + "World", options.definition().world());
    Logger.recordOutput(key + "Start", options.initialPose());
    Logger.recordOutput(key + "Input", options.input());
    Logger.recordOutput(key + "Exercise", options.exercise().name());
    Logger.recordOutput(key + "Seed", options.seed());

    Logger.recordOutput(key + "Battery", options.battery());
    Logger.recordOutput(key + "Condition", options.condition());
    Logger.recordOutput(key + "WheelGrip", options.tires().grip());
    Logger.recordOutput(key + "WheelWearMm", options.tires().wearMm());
    Logger.recordOutput(key + "FrameClearanceMm", options.frameClearanceMm());

    Logger.recordOutput(key + "SteerInertia", spec.steering().inertia());
    Logger.recordOutput(key + "SteerDragNm", spec.steering().dragNm());
    Logger.recordOutput(key + "Tire", spec.wheelDynamics().tire().toString());
    Logger.recordOutput(key + "Underbody", "MK5n 角板与梁几何估计");

    System.out.println("MuJoCo " + MujocoWorld.version() + " / combat-a / " + options);
  }

  public void record(Snapshot snapshot, Pose3d robotPose, Pose3d impactPose) {
    var batch = snapshot.current();
    var current = batch.last();
    var samples = snapshot.steps();
    var timings = snapshot.timingMs();

    Logger.recordOutput("Simulation/Physics/DeviceTime", batch.timestamp());
    Logger.recordOutput(
        "Simulation/Physics/AgeSeconds", Timer.getMonotonicTimestamp() - batch.timestamp());
    var solveMs = snapshot.solveMs().stream().mapToDouble(Double::doubleValue).toArray();
    Logger.recordOutput("Simulation/Physics/SolveMs", solveMs);
    chassisLog.record(batch, samples, robotPose);
    Logger.recordOutput("Simulation/Elevator/Position", batch.elevator().positionMeters());
    Logger.recordOutput("Simulation/Elevator/Velocity", batch.elevator().velocityMps());
    var nativeMs = snapshot.nativeMs().stream().mapToDouble(Double::doubleValue).toArray();
    Logger.recordOutput("Simulation/Physics/NativeMs", nativeMs);
    Logger.recordOutput("Simulation/Physics/TimingMs", timings);
    Logger.recordOutput("Simulation/Physics/Time", current.time());
    Logger.recordOutput("Simulation/Physics/PendingSeconds", batch.lag());
    Logger.recordOutput("Simulation/Physics/DroppedSeconds", batch.dropped());
    Logger.recordOutput("Simulation/Physics/Overflow", snapshot.overflow());
    Logger.recordOutput("Simulation/Physics/Steps", samples.size());

    recordContacts(samples, current.time());
    if (current.impact() != null) {
      ImpactLog.record(impactSpec, current.impact(), impactPose);
    }
  }

  private void recordContacts(List<Sample> samples, double now) {
    var contacts = samples.stream().flatMap(sample -> sample.contacts().stream()).toList();
    hitCount += (int) contacts.stream().filter(c -> c.phase() == Phase.BEGIN).count();
    Logger.recordOutput("Simulation/Arena/ContactCount", hitCount);

    // 极短的擦碰也应在实时画面里看得见，标记保留 0.3 s。原始接触仍逐步记录。
    for (var contact : contacts) {
      if (contact.phase() == Phase.END || !contact.involves("Robot")) {
        continue;
      }

      lastContact = contact.time();
      contactMarker =
          new Pose3d[] {
            new Pose3d(
                contact.point().x(), contact.point().y(), .43, new Rotation3d(0, Math.PI / 2, 0))
          };
    }

    if (contactMarker.length > 0 && now - lastContact > .30) {
      contactMarker = new Pose3d[0];
    }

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
}
