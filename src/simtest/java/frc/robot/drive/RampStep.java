// 从本次整车日志还原 1 ms 子步。按接触时间复算车底支撑，检查每轮的抓地预算。
// 机身原点随俯仰和侧倾移动。判断弹道与行进距离时，使用 MuJoCo 给出的整车质心。
package frc.robot.drive;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.support.SimLog.Frame;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import org.frcsim.physics.Ramp;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Translation3d;

record RampStep(
    Frame frame,
    double time,
    Pose3d pose,
    Translation3d center,
    Translation3d velocity,
    int mask,
    int rampWheels,
    double gap,
    double bodyImpulse,
    double lift,
    int bodyFaces,
    int part,
    boolean touching,
    double wheelSpeed,
    double wheelAngle) {
  static final double STEP = .001;
  private static final String KEY = "RealOutputs/Simulation/Physics/";
  private static final double EPS = 1e-6;

  // 四轮都不承重时，车梁仍可能架在坡上，保险杠也可能被后车顶住。这些时段不能拿来验算弹道。
  boolean separated() {
    return mask == 0 && gap > .001 && bodyImpulse <= EPS && !touching;
  }

  boolean supported() {
    return mask != 0 || lift > EPS;
  }

  double pitch() {
    return Math.toDegrees(pose.getRotation().getY());
  }

  double roll() {
    return Math.toDegrees(pose.getRotation().getX());
  }

  boolean level() {
    return mask == 15
        && Math.abs(pitch()) < 2
        && Math.abs(roll()) < 2
        && Math.abs(velocity.getZ()) < .10;
  }

  static List<RampStep> read(List<Frame> frames) {
    var steps = new ArrayList<RampStep>();

    for (var f : frames) {
      if (!f.output("Simulation/Run/Condition").equals("push")) {
        assertEquals(0, f.integer("RealOutputs/Simulation/Arena/ContactCount"), "碰到水平障碍");
      }

      append(steps, f);

      if (steps.isEmpty()) {
        continue;
      }

      var last = steps.getLast();
      assertEquals(f.number(KEY + "Time"), last.time, 1e-9);
      assertEquals(
          f.data().get("RealOutputs/Simulation/GroundTruth3d", Pose3d.struct, Pose3d.ZERO),
          last.pose);
      var mass = f.data().get(KEY + "MassCenter", Translation3d.struct, Translation3d.ZERO);
      assertEquals(0, mass.getDistance(last.center), 1e-8);
      assertEquals(
          f.data().get(KEY + "MassCenterVelocity", Translation3d.struct, Translation3d.ZERO),
          last.velocity);
      assertEquals(f.integer(KEY + "GroundedMask"), last.mask);
      assertEquals(
          Arrays.stream(f.numbers(KEY + "BodySupportNewtons")).sum() * RampStep.STEP,
          last.lift,
          1e-7);
    }

    assertFalse(steps.isEmpty());
    return steps;
  }

  private static void append(List<RampStep> steps, Frame f) {
    int n = Math.toIntExact(f.integer(KEY + "Steps"));
    var times = f.numbers(KEY + "StepTimes");
    var poses = f.data().get(KEY + "StepPoses3d", Pose3d.struct, new Pose3d[0]);
    var centers = points(f, "StepCenter");
    var v = points(f, "StepCenterVelocity");
    var z = f.numbers(KEY + "StepVerticalSpeed");
    var masks = integers(f, "StepGroundedMask");
    var gap = f.numbers(KEY + "StepGap");
    var normal = f.numbers(KEY + "StepNormalImpulse");
    var traction = f.numbers(KEY + "StepTractionImpulse");
    var faces = integers(f, "StepWheelFaces");
    var bodyGap = f.numbers(KEY + "StepBodyGap");
    var impulse = f.numbers(KEY + "StepBodyImpulse");
    var lift = f.numbers(KEY + "StepBodySupport");
    var parts = integers(f, "StepBodyPart");

    for (int length :
        new int[] {
          times.length,
          poses.length,
          centers.length,
          v.length,
          z.length,
          masks.length,
          bodyGap.length,
          impulse.length,
          lift.length,
          parts.length
        }) {
      assertEquals(n, length, "车身子步数量不符");
    }

    for (int length : new int[] {gap.length, normal.length, traction.length, faces.length}) {
      assertEquals(4 * n, length, "轮胎子步数量不符");
    }

    double mu = f.number(KEY + "Friction");
    var speeds = f.numbers(KEY + "StepWheelSpeed");
    var angles = f.numbers(KEY + "StepWheelAngle");

    assertEquals(4 * n, speeds.length);
    assertEquals(4 * n, angles.length);
    var touching = chassisContacts(f, times);
    var surfaces = contacts(f, times, impulse, lift, parts);

    for (int i = 0; i < n; i++) {
      if (!steps.isEmpty()) {
        assertEquals(RampStep.STEP, times[i] - steps.getLast().time, 1e-9, "物理子步跳变");
      }

      assertEquals(z[i], v[i].getZ(), 1e-9);
      int mask = 0;
      int ramp = 0;
      double minimum = bodyGap[i];

      for (int wheel = 0; wheel < 4; wheel++) {
        int j = 4 * i + wheel;
        minimum = Math.min(minimum, gap[j]);
        assertTrue(
            normal[j] >= 0 && traction[j] >= 0 && traction[j] <= mu * normal[j] + EPS, "牵引超限");

        if (normal[j] > EPS) {
          mask |= 1 << wheel;
        }

        if ((faces[j] & ~Ramp.FLOOR) != 0) {
          ramp |= 1 << wheel;
        }

        if (gap[j] > .001) {
          assertTrue(traction[j] <= EPS && normal[j] <= EPS, "离地轮传力");
        }
      }

      assertEquals(masks[i], mask);
      assertTrue(minimum >= -.003 && Double.isFinite(minimum), "车轮或车底穿入");
      var center = centers[i];
      assertTrue(Double.isFinite(center.getNorm() + v[i].getNorm()));
      steps.add(
          new RampStep(
              f,
              times[i],
              poses[i],
              center,
              v[i],
              mask,
              ramp,
              minimum,
              impulse[i],
              lift[i],
              surfaces[i],
              parts[i],
              touching[i],
              Arrays.stream(speeds, i * 4, 4 * i + 4).average().orElseThrow(),
              Arrays.stream(angles, i * 4, 4 * i + 4).average().orElseThrow()));
    }
  }

  // 后车有时在四轮离地后还抵着保险杠。这段也有外力，不能按自由落体核算。
  private static boolean[] chassisContacts(Frame f, double[] times) {
    var key = "RealOutputs/Simulation/Arena/Contact";
    var at = f.numbers(key + "Time");
    var pair = f.strings(key + "Pair");
    var phase = f.strings(key + "Phase");

    assertEquals(at.length, pair.length);
    assertEquals(at.length, phase.length);
    var touching = new boolean[times.length];

    for (int i = 0; i < at.length; i++) {
      if (phase[i].equals("END") || !pair[i].contains("Robot")) {
        continue;
      }

      int index = Arrays.binarySearch(times, at[i]);
      assertTrue(index >= 0, "车身接触与物理时间错位");
      touching[index] = true;
    }

    return touching;
  }

  // 触点是稀疏事件。同一子步可能有多个部件，或同一部件有多点同时受力。
  private static int[] contacts(
      Frame f, double[] times, double[] impulse, double[] lift, int[] parts) {
    var t = f.numbers(KEY + "BodyContactTimes");
    var jn = f.numbers(KEY + "BodyContactImpulses");
    var face = integers(f, "BodyContactFaces");
    var part = integers(f, "BodyContactParts");
    var normal = points(f, "BodyContactNormals");
    var points = points(f, "BodyContacts3d");

    for (int length :
        new int[] {jn.length, face.length, part.length, normal.length, points.length}) {
      assertEquals(t.length, length, "车底触点数量不符");
    }

    int count = f.strings(KEY + "BodyParts").length;
    var surfaces = new int[times.length];
    int k = 0;

    for (int i = 0; i < times.length; i++) {
      var upward = new double[count];
      double sum = 0;

      while (k < t.length && t[k] == times[i]) {
        assertTrue(part[k] >= 0 && part[k] < count && jn[k] >= 0);
        assertEquals(1, normal[k].getNorm(), 1e-7);
        assertTrue(Double.isFinite(points[k].getNorm()));
        sum += jn[k];
        upward[part[k]] += jn[k] * normal[k].getZ();

        if (jn[k] > EPS) {
          surfaces[i] |= face[k];
        }

        k++;
      }

      assertEquals(impulse[i], sum, 1e-7);
      assertEquals(lift[i], Arrays.stream(upward).sum(), 1e-7);
      int main = -1;

      for (int p = 0; p < count; p++) {
        if (upward[p] > 0 && (main < 0 || upward[p] > upward[main])) {
          main = p;
        }
      }

      assertEquals(parts[i], main, "承重部件不符");
    }

    assertEquals(t.length, k, "车底触点时间错位");
    return surfaces;
  }

  private static int[] integers(Frame f, String field) {
    return f.data().get(KEY + field, new int[0]);
  }

  private static Translation3d[] points(Frame f, String field) {
    return f.data().get(KEY + field, Translation3d.struct, new Translation3d[0]);
  }
}
