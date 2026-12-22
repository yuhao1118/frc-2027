// 从本次整车日志还原 2.5 ms 子步。按接触时间复算车底支撑，检查每轮的抓地预算。
// 机身原点跟着倾斜，弹道和有没有移动看独立还原的质心。
package frc.robot.drive;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.sim.ArenaModel;
import frc.robot.support.SimLog.Frame;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import org.frcsim.Ramp;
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
    int part) {
  private static final String KEY = "RealOutputs/Simulation/Physics/";
  private static final double EPS = 1e-6;

  boolean separated() {
    return mask == 0 && gap > .001 && bodyImpulse <= EPS;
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
      assertEquals(0, f.integer("RealOutputs/Simulation/Arena/ContactCount"), "碰到水平障碍");
      append(steps, f);
      if (steps.isEmpty()) continue;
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
          Arrays.stream(f.numbers(KEY + "BodySupportNewtons")).sum() * ArenaModel.STEP,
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
          v.length,
          z.length,
          masks.length,
          bodyGap.length,
          impulse.length,
          lift.length,
          parts.length
        }) assertEquals(n, length, "车身子步数量不符");
    for (int length : new int[] {gap.length, normal.length, traction.length, faces.length})
      assertEquals(4 * n, length, "轮胎子步数量不符");

    double mu = f.number(KEY + "Friction");
    var surfaces = contacts(f, times, impulse, lift, parts);
    for (int i = 0; i < n; i++) {
      if (!steps.isEmpty())
        assertEquals(ArenaModel.STEP, times[i] - steps.getLast().time, 1e-9, "物理子步跳变");
      assertEquals(z[i], v[i].getZ(), 1e-9);
      int mask = 0;
      int ramp = 0;
      double minimum = bodyGap[i];
      for (int wheel = 0; wheel < 4; wheel++) {
        int j = 4 * i + wheel;
        minimum = Math.min(minimum, gap[j]);
        assertTrue(
            normal[j] >= 0 && traction[j] >= 0 && traction[j] <= mu * normal[j] + EPS, "牵引超限");
        if (normal[j] > EPS) mask |= 1 << wheel;
        if ((faces[j] & ~Ramp.FLOOR) != 0) ramp |= 1 << wheel;
        if (gap[j] > .001) assertTrue(traction[j] <= EPS && normal[j] <= EPS, "离地轮传力");
      }
      assertEquals(masks[i], mask);
      assertTrue(minimum >= -.003 && Double.isFinite(minimum), "车轮或车底穿入");
      var offset = new Translation3d(0, 0, .20).rotateBy(poses[i].getRotation());
      var center = poses[i].getTranslation().plus(offset);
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
              parts[i]));
    }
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
    for (int length : new int[] {jn.length, face.length, part.length, normal.length, points.length})
      assertEquals(t.length, length, "车底触点数量不符");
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
        if (jn[k] > EPS) surfaces[i] |= face[k];
        k++;
      }
      assertEquals(impulse[i], sum, 1e-7);
      assertEquals(lift[i], Arrays.stream(upward).sum(), 1e-7);
      int main = -1;
      for (int p = 0; p < count; p++)
        if (upward[p] > 0 && (main < 0 || upward[p] > upward[main])) main = p;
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
