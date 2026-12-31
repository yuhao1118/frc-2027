// 把同一批物理快照转换为场地显示与整车证据。保险杠看质心，模型与相机看机身原点。
// 触点只发布一次。逐步明细只在过坡试验记录，平时也能看到轮载和车底支撑。
package combata.logging;

import combata.world.PhysicsLoop;
import combata.world.PhysicsLoop.Batch;
import combata.world.PhysicsLoop.Sample;
import java.util.Arrays;
import java.util.List;
import java.util.function.ToDoubleFunction;
import layout.ArenaLayout;
import org.frcsim.physics.SwerveChassis.Input;
import org.frcsim.physics.SwerveChassis.WheelState;
import org.frcsim.physics.Vector3;
import org.frcsim.swerve.ChassisSpec;
import org.frcsim.swerve.ChassisSpec.Part;
import org.littletonrobotics.junction.Logger;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Translation3d;

final class ChassisLog {
  private static final String KEY = "Simulation/Physics/";

  private final ChassisSpec chassis;
  private final boolean recordSteps;
  private final String[] names;
  private final Translation3d[][] outlines;
  private final Translation3d[] axles;

  ChassisLog(ChassisSpec spec, boolean recordSteps) {
    chassis = spec;
    this.recordSteps = recordSteps;
    axles =
        spec.wheels().stream()
            .map(w -> new Translation3d(w.x(), w.y(), spec.underbody().axleHeight()))
            .toArray(Translation3d[]::new);
    var parts = spec.contactParts();
    names = parts.stream().map(Part::name).toArray(String[]::new);
    outlines = new Translation3d[parts.size()][];

    for (int i = 0; i < parts.size(); i++) {
      var p = parts.get(i);
      double dx = p.length() / 2;
      double dy = p.width() / 2;
      var corners = ArenaLayout.rect(p.x() - dx, p.y() - dy, p.x() + dx, p.y() + dy);
      outlines[i] =
          Arrays.stream(corners)
              .map(c -> new Translation3d(c.getX(), c.getY(), p.bottom()))
              .toArray(Translation3d[]::new);
    }
  }

  private static Translation3d point(Vector3 v) {
    return new Translation3d(v.x(), v.y(), v.z());
  }

  private static Translation3d[] onField(Pose3d frame, Translation3d[] points) {
    var result = new Translation3d[points.length];

    for (int i = 0; i < points.length; i++) {
      result[i] = frame.getTranslation().plus(points[i].rotateBy(frame.getRotation()));
    }

    return result;
  }

  void record(Batch batch, List<Sample> samples, Pose3d pose) {
    var current = batch.last();
    Logger.recordOutput("Simulation/GroundTruth", pose.toPose2d());
    Logger.recordOutput("Simulation/GroundTruth3d", pose);
    Logger.recordOutput("Simulation/TrueVelocity", Sample.robotRelativeVelocity(current.car()));

    var driveTorqueNm = batch.torques().stream().mapToDouble(Input::driveNm).toArray();
    Logger.recordOutput("Simulation/Physics/DriveTorqueNm", driveTorqueNm);
    var steerTorqueNm = batch.torques().stream().mapToDouble(Input::steerNm).toArray();
    Logger.recordOutput("Simulation/Physics/SteerTorqueNm", steerTorqueNm);
    wheels(current, "Azimuth", WheelState::azimuth);
    wheels(current, "SteerRate", WheelState::steerRate);

    var bumper = chassis.bumper();
    var poseAtBumper = Sample.bumperPose(current.car());
    var outline = ArenaLayout.outline(bumper.length(), bumper.width(), poseAtBumper);
    Logger.recordOutput("Simulation/Arena/Bumper", outline);
    Logger.recordOutput("Simulation/Physics/MassKg", chassis.massKg());
    Logger.recordOutput("Simulation/Physics/Inertia", chassis.inertia());
    Logger.recordOutput("Simulation/Physics/WheelInertia", chassis.wheelDynamics().inertia());
    Logger.recordOutput("Simulation/Physics/Radius", chassis.wheelDynamics().radius());
    Logger.recordOutput("Simulation/Physics/Friction", chassis.wheelDynamics().friction());

    wheels(current, "WheelAngle", WheelState::radians);
    wheels(current, "WheelSpeed", WheelState::radiansPerSecond);
    wheels(current, "Slip", WheelState::longitudinalSlip);
    wheels(current, "LateralSlip", WheelState::lateralSlip);
    wheels(current, "NormalNewtons", WheelState::normalNewtons);
    wheels(current, "GripUsage", WheelState::utilization);
    wheels(current, "GripLimitNewtons", wheel -> wheel.gripLimit() / PhysicsLoop.STEP);

    var car = current.car();
    var m = car.spatial();

    Logger.recordOutput(KEY + "AngularMomentum", point(m.angularMomentum()));
    Logger.recordOutput(KEY + "MassCenter", point(m.center()));
    Logger.recordOutput(KEY + "MassCenterVelocity", point(m.centerVelocity()));
    Logger.recordOutput(KEY + "VerticalSpeed", m.centerVelocity().z());
    Logger.recordOutput(KEY + "GroundedMask", car.groundedMask());
    Logger.recordOutput(KEY + "RunValid", current.firstFault().isEmpty());
    Logger.recordOutput(KEY + "FirstFault", current.firstFault());
    Logger.recordOutput(KEY + "BodyParts", names);
    Logger.recordOutput(KEY + "BodyAxles3d", onField(pose, axles));
    double[] gaps = new double[names.length];
    double[] support = new double[names.length];

    for (int i = 0; i < names.length; i++) {
      gaps[i] = m.parts().get(i).gap();
      support[i] = m.parts().get(i).upwardImpulse() / PhysicsLoop.STEP;
      Logger.recordOutput(KEY + "BodyOutline" + i, onField(pose, outlines[i]));
    }

    Logger.recordOutput(KEY + "BodyGap", gaps);
    Logger.recordOutput(KEY + "BodySupportNewtons", support);
    contacts(samples);

    if (recordSteps) {
      steps(samples);
    }
  }

  private static void wheels(Sample current, String key, ToDoubleFunction<WheelState> read) {
    var samples = current.car().wheels().stream().mapToDouble(read).toArray();
    Logger.recordOutput("Simulation/Physics/" + key, samples);
  }

  private static void contacts(List<Sample> samples) {
    int count = 0;

    for (var sample : samples) {
      count += sample.car().spatial().contacts().size();
    }

    var points = new Translation3d[count];
    var normals = new Translation3d[count];
    double[] times = new double[count];
    double[] impulses = new double[count];
    int[] parts = new int[count];
    int[] faces = new int[count];
    int i = 0;

    for (var sample : samples) {
      for (var hit : sample.car().spatial().contacts()) {
        points[i] = point(hit.point());
        normals[i] = point(hit.normal());
        times[i] = sample.time();
        impulses[i] = hit.normalImpulse();
        parts[i] = hit.part();
        faces[i] = hit.faces();
        i++;
      }
    }

    Logger.recordOutput(KEY + "BodyContacts3d", points);
    Logger.recordOutput(KEY + "BodyContactNormals", normals);
    Logger.recordOutput(KEY + "BodyContactTimes", times);
    Logger.recordOutput(KEY + "BodyContactImpulses", impulses);
    Logger.recordOutput(KEY + "BodyContactParts", parts);
    Logger.recordOutput(KEY + "BodyContactFaces", faces);
  }

  private static void steps(List<Sample> samples) {
    int count = samples.size();
    double[] times = new double[count];
    var poses = new Pose3d[count];
    var centers = new Translation3d[count];
    var rotation = new double[4 * count];
    var speed = new double[4 * count];
    var velocities = new Translation3d[count];
    double[] vertical = new double[count];

    int[] masks = new int[count];
    double[] gaps = new double[4 * count];
    double[] normal = new double[4 * count];
    double[] traction = new double[4 * count];
    int[] surfaces = new int[4 * count];

    double[] bodyGap = new double[count];
    double[] impulse = new double[count];
    double[] support = new double[count];
    int[] part = new int[count];

    for (int i = 0; i < count; i++) {
      var sample = samples.get(i);
      var car = sample.car();
      var m = car.spatial();
      times[i] = sample.time();
      poses[i] = Sample.bodyPose(car);
      centers[i] = point(m.center());
      velocities[i] = point(m.centerVelocity());
      vertical[i] = m.centerVelocity().z();
      masks[i] = car.groundedMask();

      for (int j = 0; j < 4; j++) {
        var wheel = car.wheels().get(j);
        int index = 4 * i + j;
        rotation[index] = wheel.radians();
        speed[index] = wheel.radiansPerSecond();
        gaps[index] = wheel.gap();
        normal[index] = wheel.normalImpulse();
        traction[index] = wheel.tractionImpulse();
        surfaces[index] = wheel.faces();
      }

      // 最小间隙和最大支撑冲量可能来自不同零件。part 标记向上冲量最大的零件，没有支撑时为 −1。
      bodyGap[i] = Double.POSITIVE_INFINITY;
      part[i] = -1;
      double largest = 0;

      for (int j = 0; j < m.parts().size(); j++) {
        var p = m.parts().get(j);
        bodyGap[i] = Math.min(bodyGap[i], p.gap());
        impulse[i] += p.normalImpulse();
        support[i] += p.upwardImpulse();

        if (p.upwardImpulse() > largest) {
          part[i] = j;
          largest = p.upwardImpulse();
        }
      }
    }

    Logger.recordOutput(KEY + "StepTimes", times);
    Logger.recordOutput(KEY + "StepCenter", centers);
    Logger.recordOutput(KEY + "StepWheelAngle", rotation);
    Logger.recordOutput(KEY + "StepWheelSpeed", speed);
    Logger.recordOutput(KEY + "StepPoses3d", poses);
    Logger.recordOutput(KEY + "StepCenterVelocity", velocities);
    Logger.recordOutput(KEY + "StepVerticalSpeed", vertical);

    Logger.recordOutput(KEY + "StepGroundedMask", masks);
    Logger.recordOutput(KEY + "StepGap", gaps);
    Logger.recordOutput(KEY + "StepNormalImpulse", normal);
    Logger.recordOutput(KEY + "StepTractionImpulse", traction);
    Logger.recordOutput(KEY + "StepWheelFaces", surfaces);

    Logger.recordOutput(KEY + "StepBodyGap", bodyGap);
    Logger.recordOutput(KEY + "StepBodyImpulse", impulse);
    Logger.recordOutput(KEY + "StepBodySupport", support);
    Logger.recordOutput(KEY + "StepBodyPart", part);
  }
}
